% The README, without its badge to this site, around the figure.

```{include} ../README.md
:relative-docs: docs/
:relative-images:
:end-before: <!-- docs/index.md leaves out the docs badge. -->
```

```{include} ../README.md
:relative-docs: docs/
:relative-images:
:start-after: <!-- docs/index.md goes on here. -->
:end-before: <!-- docs/index.md puts the docs site's bucket graph figure here. -->
```

% Drawn by figures/make_bucket_graph.py from the library's own bucket graph;
% one copy per colour mode.

```{figure} figures/bucket-graph-light.svg
:figclass: only-light
:align: center
:width: 640px
:alt: Seven vertices as columns over a time axis, each with its time window split into buckets, and thin arcs joining buckets of one column to buckets of the next ones. One path of buckets and arcs from source to sink is highlighted.

The bucket graph of a small SPPRC with one resource, time: a column per vertex
from the source `s` to the sink `t`, its time window cut into buckets at most 10 wide,
and the bucket arcs between them. Highlighted is the optimal path, with the
time at which it reaches each bucket.
```

```{figure} figures/bucket-graph-dark.svg
:figclass: only-dark
:align: center
:width: 640px
:alt: Seven vertices as columns over a time axis, each with its time window split into buckets, and thin arcs joining buckets of one column to buckets of the next ones. One path of buckets and arcs from source to sink is highlighted.

The bucket graph of a small SPPRC with one resource, time: a column per vertex
from the source `s` to the sink `t`, its time window cut into buckets at most 10 wide,
and the bucket arcs between them. Highlighted is the optimal path, with the
time at which it reaches each bucket.
```

```{include} ../README.md
:relative-docs: docs/
:relative-images:
:start-after: <!-- docs/index.md puts the docs site's bucket graph figure here. -->
```

```{toctree}
:hidden:

cpp
development
internals
```
