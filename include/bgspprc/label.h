#pragma once

#include "types.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <vector>

namespace bgspprc {

/// Label for the SPPRC labeling algorithm.
///
/// Template parameter Pack is a ResourcePack<Rs...>.
/// Labels are allocated from a per-bucket pool (BucketLabelPool) for cache
/// locality — labels in the same bucket are physically contiguous in memory.
///
/// Member order keeps the label free of padding: the 4-byte and 1-byte
/// fields fill the first 16 bytes, the 8-byte ones follow, and the resource
/// states come last. A pack whose states take at most 8 bytes (ng, or one
/// standard resource) thus makes a 64-byte label, one cache line in the
/// pool's 64-byte aligned blocks (#217; tests/test_bucket_graph.cpp holds it).
///
/// The four flags are 1-bit fields of one byte, so they share one memory
/// location: only the thread labelling the label's direction writes them;
/// a parallel compaction task only reads `dominated` (#239). `children`
/// is a plain member beside them, never in that location.
template <typename Pack>
struct Label {
    /// The most children the count holds: there it sticks (#239).
    static constexpr uint16_t kChildrenSaturated = 0xFFFF;

    int vertex = -1;
    int bucket = -1;
    int parent_arc = -1;
    Direction dir = Direction::Forward;

    bool extended : 1 = false;
    bool dominated : 1 = false;
    // Every label on the parent chain is at this vertex: a start label,
    // possibly jump-boosted, rather than a path that left and came back.
    bool at_start : 1 = false;
    // Out of every bucket vector (release_parents, #240): set where the
    // label physically leaves one.
    bool dropped : 1 = false;
    // Labels inserted into a bucket with this one as their parent and not
    // freed since (release_parents, #240). Sticks at kChildrenSaturated.
    uint16_t children = 0;

    double cost = INF;       // reduced cost
    double real_cost = INF;  // original cost (without duals)

    // Main resource consumptions (up to 2 main resources define bucket grid)
    std::array<double, 2> q = {0.0, 0.0};

    Label* parent = nullptr;

    // Compile-time resource states
    Pack::StatesTuple resource_states{};

    /// Reconstruct path from source to this label (forward labels).
    void get_path(std::vector<int>& vertices, std::vector<int>& arcs) const {
        vertices.clear();
        arcs.clear();
        for (const Label* l = this; l != nullptr; l = l->parent) {
            vertices.push_back(l->vertex);
            if (l->parent_arc >= 0) {
                arcs.push_back(l->parent_arc);
            }
        }
        std::ranges::reverse(vertices);
        std::ranges::reverse(arcs);
    }

    /// Get subpath for backward labels: returns vertices/arcs in forward
    /// order (current_vertex → ... → sink). No reversal since backward
    /// parent chains naturally point toward the sink.
    void get_backward_subpath(std::vector<int>& vertices, std::vector<int>& arcs) const {
        vertices.clear();
        arcs.clear();
        for (const Label* l = this; l != nullptr; l = l->parent) {
            vertices.push_back(l->vertex);
            if (l->parent_arc >= 0) {
                arcs.push_back(l->parent_arc);
            }
        }
    }
};

/// Per-bucket arena allocator for labels.
///
/// Each bucket gets its own mini-arena of contiguous label blocks,
/// so labels in the same bucket are physically adjacent in memory.
/// This improves cache locality during dominance checks and
/// concatenation, where labels from the same bucket are accessed
/// sequentially.
///
/// A bucket's blocks hold kBlockLabels labels each, or, with growing blocks
/// (resize's grow_blocks, #235), kFirstBlockLabels in its first block and
/// twice as many in each next one up to kBlockLabels, so a bucket that holds
/// few labels takes a small block. Growing blocks are carved from
/// pool-owned slabs, so they cost fewer allocations than full ones: the
/// first slab holds kFirstSlabBlocks full blocks and each next one twice as
/// many, up to kSlabBlocks, so a small solve keeps a small pool.
///
/// A pool shares no cache line with what lies beside it: allocate() writes its
/// counts for every label, and the engine holds the two directions' pools side
/// by side, each written by its own thread (#366). 128 bytes, not 64, for
/// cores with 128-byte lines and those that fetch lines in pairs; a pool takes
/// 128 bytes either way.
template <typename Pack>
class alignas(128) BucketLabelPool {
public:
    BucketLabelPool() = default;
    ~BucketLabelPool() { clear(); }

    BucketLabelPool(const BucketLabelPool&) = delete;
    BucketLabelPool& operator=(const BucketLabelPool&) = delete;
    // By hand: a defaulted move assignment would leak the blocks this pool
    // held, and leave the source pointing into the blocks it gave away.
    BucketLabelPool(BucketLabelPool&& other) noexcept { take(other); }
    BucketLabelPool& operator=(BucketLabelPool&& other) noexcept {
        if (this != &other) {
            clear();
            take(other);
        }
        return *this;
    }

    /// (Re-)initialize for n_buckets, with growing blocks or not. Clears all
    /// existing allocations.
    void resize(int n_buckets, bool grow_blocks = false) {
        clear();
        arenas_.assign(static_cast<std::size_t>(n_buckets), BucketArena{});
        grow_blocks_ = grow_blocks;
    }

    /// Allocate a label from bucket bi's arena. Throws std::bad_alloc, with
    /// the pool as it was, when a block cannot be allocated.
    Label<Pack>* allocate(int bi) {
        assert(bi >= 0 && bi < static_cast<int>(arenas_.size()));
        auto& arena = arenas_[static_cast<std::size_t>(bi)];
        char* slot = arena.free_head;
        if (slot != nullptr) {
            std::memcpy(static_cast<void*>(&arena.free_head), slot, sizeof(char*));
        } else {
            if (arena.free_pos >= arena.block_end) [[unlikely]] {
                allocate_block(arena);
            }
            slot = arena.free_pos;
            arena.free_pos += label_size();
            ++slots_;
        }
        auto* label = new (slot) Label<Pack>{};
        ++count_;
        return label;
    }

    /// Give back a label allocated from bucket bi's arena, for its next
    /// allocate(bi) to reuse. Only for a label nothing points to: neither a
    /// bucket nor a child label may hold it. Labeling extends every feasible
    /// move and rejects most of them at insertion; without this the pool
    /// kept them all (#197). release_dominated (on by default) also gives back
    /// labels dominance took out of their bucket before they were extended
    /// (#231), and release_parents those out of their bucket once their last
    /// child is gone (#240). count() still counts every allocation. Touches only bi's
    /// arena, so releases into distinct arenas may run concurrently.
    void release(int bi, Label<Pack>* label) {
        assert(bi >= 0 && bi < static_cast<int>(arenas_.size()));
        auto& arena = arenas_[static_cast<std::size_t>(bi)];
        auto* slot = reinterpret_cast<char*>(label);
        std::memcpy(slot, static_cast<const void*>(&arena.free_head), sizeof(char*));
        arena.free_head = slot;
        ++arena.released;
    }

    /// Release all memory and reset state.
    void clear() {
        for (auto* block : blocks_) {
            std::free(block);
        }
        blocks_.clear();
        arenas_.clear();
        slab_pos_ = nullptr;
        slab_left_ = 0;
        slab_blocks_ = kFirstSlabBlocks;
        bytes_ = 0;
        count_ = 0;
        slots_ = 0;
    }

    /// Labels allocated since the last resize() or clear(), released ones included.
    [[nodiscard]] std::size_t count() const { return count_; }

    /// Bytes of the blocks opened since the last resize() or clear() (#230),
    /// each counted as it opens. With growing blocks a slab's rest, too small
    /// for the next block, counts once a new slab replaces it; the current
    /// slab's rest does not, so the pool holds up to one slab more.
    [[nodiscard]] std::size_t bytes() const { return bytes_; }

    /// Slots carved from blocks since the last resize() or clear(). A
    /// released slot is reused only by its own bucket's arena and none goes
    /// back to the system before clear(), so this is the sum over buckets of
    /// the most labels each arena held at once: an upper bound on the pool's
    /// peak live labels. count() less this is the allocations a released
    /// slot served.
    [[nodiscard]] std::size_t slots() const { return slots_; }

    /// Labels given back (release()) since the last resize() or clear().
    /// Counted per arena, so releases into distinct arenas stay
    /// independent; this sums them, one pass over the arenas.
    [[nodiscard]] std::size_t released() const {
        std::size_t n = 0;
        for (const auto& arena : arenas_) {
            n += arena.released;
        }
        return n;
    }

    static constexpr std::size_t kBlockLabels = 64;  // labels per block (4 KB at 64 B a label)
    // A growing arena's first block (#235); each next one doubles, up to
    // kBlockLabels.
    static constexpr std::size_t kFirstBlockLabels = 8;
    // Full blocks in the first slab growing blocks are carved from (16 KB at
    // 64 B a label); each next slab doubles, up to kSlabBlocks (256 KB).
    static constexpr std::size_t kFirstSlabBlocks = 4;
    static constexpr std::size_t kSlabBlocks = 64;

private:
    static constexpr std::size_t kCacheLine = 64;
    static constexpr unsigned kMaxGrowSteps = std::countr_zero(kBlockLabels / kFirstBlockLabels);
    static_assert(std::has_single_bit(kBlockLabels / kFirstBlockLabels) &&
                  kFirstBlockLabels <= kBlockLabels);
    static_assert(kFirstSlabBlocks >= 1 && kFirstSlabBlocks <= kSlabBlocks);

    // 32 bytes, one per bucket: the growth step shares released's word.
    struct BucketArena {
        char* free_pos = nullptr;
        char* block_end = nullptr;
        char* free_head = nullptr;        // released slots, each holding the next one's address
        std::uint64_t released : 59 = 0;  // release() calls (released())
        std::uint64_t grow_step : 5 = 0;  // growing: the next block holds kFirstBlockLabels << it
    };
    static_assert(kMaxGrowSteps < 32);

    static constexpr std::size_t label_size() {
        std::size_t sz = sizeof(Label<Pack>);
        return (sz + 7) & ~std::size_t{7};
    }

    static constexpr std::size_t block_alignment() {
        return std::max(alignof(Label<Pack>), kCacheLine);
    }

    static constexpr std::size_t block_bytes(std::size_t labels = kBlockLabels) {
        std::size_t alignment = block_alignment();
        return (label_size() * labels + alignment - 1) & ~(alignment - 1);
    }

    /// Takes other's blocks and state into this pool, which must be empty
    /// (cleared), and leaves other empty.
    void take(BucketLabelPool& other) noexcept {
        arenas_.swap(other.arenas_);
        blocks_.swap(other.blocks_);
        slab_pos_ = other.slab_pos_;
        slab_left_ = other.slab_left_;
        slab_blocks_ = other.slab_blocks_;
        bytes_ = other.bytes_;
        count_ = other.count_;
        slots_ = other.slots_;
        grow_blocks_ = other.grow_blocks_;
        other.clear();  // its vectors hold this pool's empty ones now
    }

    void allocate_block(BucketArena& arena) {
        if (grow_blocks_) {
            carve_block(arena);
            return;
        }
        std::size_t bytes = block_bytes();
        std::size_t alignment = block_alignment();
        // Its place first: growing blocks_ may throw, and would leak the block (#186).
        blocks_.push_back(nullptr);
        auto* block = static_cast<char*>(std::aligned_alloc(alignment, bytes));
        if (block == nullptr) {
            blocks_.pop_back();
            throw std::bad_alloc();
        }
        blocks_.back() = block;
        bytes_ += bytes;
        arena.free_pos = block;
        arena.block_end = block + bytes;
    }

    /// A growing arena's next block, from the current slab, or from a new
    /// one when the current slab's rest is too small (that rest stays
    /// unused, and bytes() counts it then). bytes() counts each block as it
    /// opens, as allocate_block does, so the memory cap moves by a block,
    /// not a slab. Throws std::bad_alloc, with the pool as it was, when a
    /// slab cannot be allocated.
    void carve_block(BucketArena& arena) {
        const std::size_t bytes = block_bytes(kFirstBlockLabels << arena.grow_step);
        if (slab_left_ < bytes) {
            const std::size_t slab = slab_blocks_ * block_bytes();
            blocks_.push_back(nullptr);  // its place first, as in allocate_block (#186)
            auto* block = static_cast<char*>(std::aligned_alloc(block_alignment(), slab));
            if (block == nullptr) {
                blocks_.pop_back();
                throw std::bad_alloc();
            }
            blocks_.back() = block;
            bytes_ += slab_left_;
            slab_pos_ = block;
            slab_left_ = slab;
            slab_blocks_ = std::min(2 * slab_blocks_, kSlabBlocks);
        }
        arena.free_pos = slab_pos_;
        arena.block_end = slab_pos_ + bytes;
        slab_pos_ += bytes;
        slab_left_ -= bytes;
        bytes_ += bytes;
        if (arena.grow_step < kMaxGrowSteps) {
            ++arena.grow_step;
        }
    }

    std::vector<BucketArena> arenas_;
    std::vector<char*> blocks_;                   // all allocated blocks, or slabs (for cleanup)
    char* slab_pos_ = nullptr;                    // growing: the current slab's first free byte
    std::size_t slab_left_ = 0;                   // growing: bytes left in the current slab
    std::size_t slab_blocks_ = kFirstSlabBlocks;  // growing: the next slab, in full blocks
    std::size_t bytes_ = 0;                       // bytes()
    std::size_t count_ = 0;
    std::size_t slots_ = 0;
    bool grow_blocks_ = false;
};

}  // namespace bgspprc
