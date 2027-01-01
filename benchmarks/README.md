# gnss-parser Benchmarks

This directory is a detached Cargo workspace containing a deterministic
benchmark harness for `gnss-parser`. It is excluded from the product workspace
so benchmark code and tooling never enter the product dependency graph; its
only dependency is the path crate `../crates/gnss-parser`, and its lockfile
contains only those two packages.

## Running

From this directory, on the pinned Rust 1.101.0 toolchain:

```text
cargo run --release
```

The harness prints three sections:

- decode throughput for the NMEA, PUBX, UBX, RTCM, mixed, and maximum-size
  PUBX,03 corpora;
- stream throughput for per-protocol and mixed streams fed in 64-byte chunks;
- worst-case rerun work for dense NMEA starts, dense UBX sync bytes, dense
  RTCM preambles, a maximum-size PUBX,03 message, and truncated PUBX,03
  messages.

Inputs are generated deterministically from the public protocol examples and
fixed builders used by the crate tests; there is no randomness and no clock in
the input generation. Timings depend on the host and runtime load, while the
parser statistics (valid/error counts, skipped noise, resync work bytes) are
deterministic for a given binary and configuration. A nonzero exit status means
a corpus did not decode as expected, a work counter was non-deterministic
between the two validation runs, or a documented worst-case amplification was
not observed.

The `pubx03_max` and `pubx03_max_255_sats` cases use a parser configuration
with `max_nmea_bytes = 4096` so a PUBX,03 sentence with 255 satellite groups
fits. All other cases use the default strict configuration with
`StreamParser<8192>`, a 64-byte feed chunk, and the default resync work budget.
