# Changelog

## Unreleased

- Constant groups of distinct, non-consecutive unsigned values, each zero or a power of two, become BitFlags.jl bit flags instead of EnumX enums, so `SERVICE.GPS | SERVICE.GALILEO` works for `sensor_msgs/NavSatStatus`.

## 0.1.1 (2026-11-13)

- `copy!` no longer allocates.
- Generated files show `@override` defaults as written in the source, e.g. `0.0m/s` instead of `(0.0m) / s`.

## 0.1.0 (2026-10-29)

- Initial public release.
