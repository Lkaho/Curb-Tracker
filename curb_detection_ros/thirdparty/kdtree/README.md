# kdtree (vendored)

A small k-d tree library used by `curb_detection` for the radius queries of
its DBSCAN clustering (`curb_detection::runDbscan` in `src/core/dbscan.cpp`).
It is built as the private static library `curb_detection_kdtree` and linked
only into `curb_detection_core`.

## Origin

- Library: "kdtree" by John Tsiombikas; single nearest neighbour search by
  Tamas Nepusz.
- Upstream: <https://github.com/jtsiombikas/kdtree>
  (<https://github.com/sdeming/kdtree> is a mirror).
- The files here were taken from the copy bundled in
  [CallmeNezha/SimpleDBSCAN](https://github.com/CallmeNezha/SimpleDBSCAN) at
  commit `80c244f7f3898f7084aff49f3fedfd0a2d1d17a7`, where the C source is
  renamed to `kdtree.cpp` (and therefore compiled as C++).

## License

BSD-3-Clause, Copyright (C) 2007-2009 John Tsiombikas. The full license text
is in the header comment of both `kdtree.h` and `kdtree.cpp`.

## Local modifications

Relative to the SimpleDBSCAN copy at the commit above:

- `kdtree.h`: unchanged.
- `kdtree.cpp`: the only change is the removed line
  `#include <windows.h> // replace <pthread.h> if Unix-like system`.
  Nothing in the file uses threads, so no replacement header is needed.

Relative to this repository's former copy `src/kdtree.cpp` (which included the
header from the external `DBSCAN/` directory):

- `#include <pthread.h>` was removed.
- `#include <DBSCAN/kdtree.h>` became `#include "kdtree.h"`.

## Build

`curb_detection_kdtree` is compiled with hidden symbol visibility
(`C_VISIBILITY_PRESET` / `CXX_VISIBILITY_PRESET hidden`), so the `kd_*`
functions are not exported from `libcurb_detection_core.so`.
