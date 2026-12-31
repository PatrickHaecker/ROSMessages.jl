# Changelog

## Unreleased

- `ROSMessages.serialize!` and `ROSMessages.deserialize!` convert messages to and from the CDR bytes of the ROS middleware, e.g. the payloads of rosbag2 recordings.
- `ROSMessages.typehash` returns the hash of the type description of a message type, which rosbag2 stores with each topic since Jazzy.

## 0.2.0 (2026-12-21)

This release breaks code that relies on the integer type of a field holding the values of a constant group, or on a constant group whose name, members or kind (enum or bit flags) changed, as described below.

- Constant groups of distinct, non-consecutive unsigned values, each zero or a power of two, become BitFlags.jl bit flags instead of EnumX enums, so `SERVICE.GPS | SERVICE.GALILEO` works for `sensor_msgs/NavSatStatus`.
- An override of a sequence or string field with elements of another size or alignment, e.g. `Sequence{Int64}` for `int32[]`, now throws during import instead of reading past the C data. This also holds for the sequences and strings in arrays, sequence elements and nested messages.
- A field holding the values of a constant group has the group type, e.g. `status::STATUS.T` in `sensor_msgs/NavSatStatus`, unless an override sets its type. Overrides can use the group types, e.g. `@override status::STATUS.T = STATUS.FIX`.
- Constant groups are the constants that follow each other with increasing values, named by their common prefix or by the field holding their values, e.g. `LEVEL.OK` in `diagnostic_msgs/DiagnosticStatus`. This also fixes split groups like `RELIABILITY_BEST` in `rosgraph_msgs/QoSProfile` and false ones like `LINE` in `visualization_msgs/Marker`.
- A type override of a numeric field without a default gets the ROS default converted to the new type, or its bits for an enum or bit flag type, so `@override service::UInt16` no longer fails on `UInt16()`.
- `@override GROUP as NEW_NAME` renames a constant group, so messages with groups of the same name, like `LEVEL` in `diagnostic_msgs/DiagnosticStatus` and `rcl_interfaces/Log`, can be imported into one module.
- A type that fails its layout check gets no `rosname` and C methods, so a later import of its ROS type no longer reuses it.
- A generated file is only written after the types passed their layout checks, so it no longer shows a rejected override.
- Services support overrides, each starting with the part it overrides, like `@override Request.mode::Mode`. A constant group of the same name in both parts, like `MODE`, is named `MODE_REQUEST` and `MODE_RESPONSE`.
- Generated files also show `@override` types as written in the source, and defaults containing a macro call like `u"m"`, e.g. `typeof(0.0u"m")` instead of `typeof(0.0 * u"m")`. As before, this holds for types and defaults written on one line.

## 0.1.1 (2026-11-13)

- `copy!` no longer allocates.
- Generated files show `@override` defaults as written in the source, e.g. `0.0m/s` instead of `(0.0m) / s`.

## 0.1.0 (2026-10-29)

- Initial public release.
