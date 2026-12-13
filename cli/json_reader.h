#pragma once

/// A strict pull reader for JSON (RFC 8259), for instance files with a fixed
/// schema: the caller walks the text with object(), array(), string(),
/// integer() and number(), and skip()s what it does not use, so nothing is
/// kept of a field that is not read. Errors are std::runtime_errors that name
/// the field and the byte, never the text there.

#include <cctype>
#include <charconv>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace bgspprc::io {

class JsonReader {
public:
    /// Borrows text, which must outlive the reader. kind starts its errors.
    JsonReader(std::string_view text, std::string_view kind) : text_(text), kind_(kind) {}

    /// Read an object: f(key) for each member, which must read its value or
    /// skip() it. A key given twice is refused, as either could be meant, and
    /// so is an object without one of the required keys.
    template <typename F>
    void object(F&& f, std::initializer_list<std::string_view> required = {}) {
        const Nested nested(*this);
        expect('{');
        std::set<std::string, std::less<>> keys;
        if (!accept('}')) {
            do {
                const std::string key = string();
                expect(':');
                const std::size_t outer = path_.size();
                path_ += (outer == 0 ? "" : ".") + key;
                if (!keys.insert(key).second) {
                    fail("given twice");
                }
                f(std::string_view(key));
                path_.resize(outer);
            } while (accept(','));
            expect('}');
        }
        for (const std::string_view key : required) {
            if (!keys.contains(key)) {
                fail(std::string(key) + " is missing");
            }
        }
    }

    /// Read an array: f() for each element, which must read it or skip() it.
    template <typename F>
    void array(F&& f) {
        const Nested nested(*this);
        expect('[');
        if (accept(']')) {
            return;
        }
        do {
            f();
        } while (accept(','));
        expect(']');
    }

    /// Read a string. A \u escape is checked but kept as it is written: no
    /// key or value these formats read needs one.
    std::string string() {
        expect('"');
        std::string out;
        while (true) {
            const char c = next();
            if (c == '"') {
                return out;
            }
            if (static_cast<unsigned char>(c) < 0x20) {
                fail("control character in a string");
            }
            if (c == '\\') {
                escape(out);
            } else {
                out += c;
            }
        }
    }

    /// Read a number within double's range.
    double number() {
        double out = 0;
        convert(number_token(), out);
        return out;
    }

    /// Read a number written as an integer (no fraction or exponent) that
    /// fits an int.
    int integer() {
        int out = 0;
        convert(number_token(), out);
        return out;
    }

    /// Read one value of any type, checking its syntax, and drop it.
    void skip() {
        space();
        switch (pos_ < text_.size() ? text_[pos_] : '\0') {
            case '{':
                object([this](std::string_view) { skip(); });
                return;
            case '[':
                array([this] { skip(); });
                return;
            case '"':
                string();
                return;
            case 't':
                literal("true");
                return;
            case 'f':
                literal("false");
                return;
            case 'n':
                literal("null");
                return;
            default:
                number_token();
        }
    }

    /// Require the end of the text.
    void end() {
        space();
        if (pos_ != text_.size()) {
            fail("data after the end");
        }
    }

    /// Throw for the field being read.
    [[noreturn]] void fail(std::string_view what) const {
        std::string msg = kind_ + ": ";
        if (!path_.empty()) {
            msg += path_ + ": ";
        }
        msg += what;
        msg += " (byte " + std::to_string(pos_) + ")";
        throw std::runtime_error(msg);
    }

private:
    /// Deeper nesting than any format here has is refused rather than
    /// recursed into.
    static constexpr int kMaxDepth = 64;

    /// One level of nesting, for as long as it is read.
    class Nested {
    public:
        explicit Nested(JsonReader& reader) : reader_(reader) {
            if (reader_.depth_ == kMaxDepth) {
                reader_.fail("nested too deep");
            }
            ++reader_.depth_;
        }
        ~Nested() { --reader_.depth_; }
        Nested(const Nested&) = delete;
        Nested& operator=(const Nested&) = delete;
        Nested(Nested&&) = delete;
        Nested& operator=(Nested&&) = delete;

    private:
        JsonReader& reader_;
    };

    void space() {
        while (pos_ < text_.size() && (text_[pos_] == ' ' || text_[pos_] == '\t' ||
                                       text_[pos_] == '\n' || text_[pos_] == '\r')) {
            ++pos_;
        }
    }

    bool accept(char c) {
        space();
        if (pos_ == text_.size() || text_[pos_] != c) {
            return false;
        }
        ++pos_;
        return true;
    }

    void expect(char c) {
        if (!accept(c)) {
            fail(std::string("expected '") + c + "'");
        }
    }

    char next() {
        if (pos_ == text_.size()) {
            fail("unexpected end");
        }
        return text_[pos_++];
    }

    void literal(std::string_view word) {
        if (text_.substr(pos_, word.size()) != word) {
            fail("expected a value");
        }
        pos_ += word.size();
    }

    void escape(std::string& out) {
        const char c = next();
        switch (c) {
            case '"':
            case '\\':
            case '/':
                out += c;
                return;
            case 'b':
                out += '\b';
                return;
            case 'f':
                out += '\f';
                return;
            case 'n':
                out += '\n';
                return;
            case 'r':
                out += '\r';
                return;
            case 't':
                out += '\t';
                return;
            case 'u':
                out += "\\u";
                for (int k = 0; k < 4; ++k) {
                    const char hex = next();
                    if (std::isxdigit(static_cast<unsigned char>(hex)) == 0) {
                        fail("malformed escape");
                    }
                    out += hex;
                }
                return;
            default:
                fail("malformed escape");
        }
    }

    /// The digits at pos_, at least one.
    void digits() {
        const std::size_t begin = pos_;
        while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') {
            ++pos_;
        }
        if (pos_ == begin) {
            fail("expected a number");
        }
    }

    [[nodiscard]] bool at(std::string_view any) const {
        return pos_ < text_.size() && any.contains(text_[pos_]);
    }

    /// One number by JSON's grammar, which from_chars' is wider than: that
    /// takes nan, inf and leading zeros.
    std::string_view number_token() {
        space();
        const std::size_t begin = pos_;
        if (at("-")) {
            ++pos_;
        }
        if (at("0")) {
            ++pos_;
        } else {
            digits();
        }
        if (at(".")) {
            ++pos_;
            digits();
        }
        if (at("eE")) {
            ++pos_;
            if (at("+-")) {
                ++pos_;
            }
            digits();
        }
        return text_.substr(begin, pos_ - begin);
    }

    template <typename T>
    void convert(std::string_view token, T& out) const {
        const auto [end, ec] = std::from_chars(token.data(), token.data() + token.size(), out);
        if (ec == std::errc::result_out_of_range) {
            fail("number out of range");
        }
        if (ec != std::errc{} || end != token.data() + token.size()) {
            fail("expected an integer");
        }
    }

    std::string_view text_;
    std::string kind_;
    std::string path_;  // of the field being read, as in "arcs.tail"
    std::size_t pos_ = 0;
    int depth_ = 0;
};

}  // namespace bgspprc::io
