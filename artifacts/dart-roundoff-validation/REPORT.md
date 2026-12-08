# DART roundoff validation

Tested commit `197ed2c` on `review/pgc-measured-motion-6bb2807`. Production code was not changed. The v2 library was not built.

## R0

The fixture was rebuilt against the loaded stock library `libdart.so.6.13`, sha256 `cb4f008188d1ea13cba9b43470c9d46cf819e8df0e4fdc818fa1e4f81b396426`. The earlier v1 candidate install no longer exists, so it was not reused and was not rebuilt.

Default run keeps `error_allowance=0`. Diagnostic run sets `1e-10` only inside the fixture. Both produce 18 rows: 10 pass, 8 fail, and the pass/fail pattern is identical. The 8 failures are the loaded inward cases. Initial positions sit about 1e-14 m outside the stop, inside the diagnostic allowance, and still do not move. Unloaded inward motion and the outward safety cases pass.

A diagnostic pass would have supported the early position-check explanation. It did not. v2 was not compiled.

## R1 and R2

NOT TESTED.
