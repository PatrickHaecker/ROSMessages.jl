"""
    CLayout(fields, size, alignment)

Describe the memory layout of the C struct of a ROS message: the offset and size of each field, the size of the struct and its alignment.
"""
struct FieldLayout
    offset::Int
    size::Int
end

struct CLayout
    fields::Vector{FieldLayout}
    size::Int
    alignment::Int
end

"""
    clayout(def::Definition, definition)

Compute the layout of the C struct for `def`, calling `definition(name::MsgName)` for the definitions of nested messages.

C places each field at the next multiple of its alignment and pads the struct to a multiple of its largest alignment. Julia lays out primitive types like C, so their `sizeof` and alignment apply.

```jldoctest
julia> header = ROSMessages.read_definition(ROSMessages.MsgName("std_msgs", "msg", "Header"));

julia> layout = ROSMessages.clayout(header, ROSMessages.read_definition);

julia> ([(field.offset, field.size) for field in layout.fields], layout.size, layout.alignment)
([(0, 8), (8, 24)], 32, 8)

julia> point = ROSMessages.parse_definition("uint8 kind\\nfloat64[3] xyz\\nuint8 flag", ROSMessages.MsgName("p", "msg", "P"));

julia> layout = ROSMessages.clayout(point, ROSMessages.read_definition);

julia> ([(field.offset, field.size) for field in layout.fields], layout.size, layout.alignment)
([(0, 1), (8, 24), (32, 1)], 40, 8)
```
"""
function clayout(def::Definition, definition)
    fields = FieldLayout[]
    offset = 0
    alignment = 1
    for field in def.fields
        size, align = csize(field.type, definition)
        offset = cld(offset, align) * align
        push!(fields, FieldLayout(offset, size))
        offset += size
        alignment = max(alignment, align)
    end
    return CLayout(fields, cld(offset, alignment) * alignment, alignment)
end

# The element type that a sequence or string of type `T` points to, which for a string are its code units, or `nothing` for any other type.
sequenceeltype(::Type) = nothing
sequenceeltype(::Type{Sequence{T}}) where T = T
sequenceeltype(::Type{ROSString}) = UInt8
sequenceeltype(::Type{ROSU16String}) = UInt16

# The sequences and strings of a field of ROS type `T` at `offset`, recursively through nested messages and arrays, as pairs of their offset and the `(; size, alignment, pointers)` of their elements, in order of their offset.
function rospointers(T::Type, definition, offset::Int = 0)
    E = sequenceeltype(T)
    isnothing(E) && return Pair{Int, NamedTuple}[]
    size, alignment = csize(E, definition)
    return Pair{Int, NamedTuple}[offset => (; size, alignment, pointers = Tuple(rospointers(E, definition)))]
end
function rospointers(::Type{SVector{N, T}}, definition, offset::Int = 0) where {N, T}
    inner = rospointers(T, definition)
    isempty(inner) && return inner
    stride = first(csize(T, definition))
    return Pair{Int, NamedTuple}[offset + k * stride + o => p for k in 0:N-1 for (o, p) in inner]
end
function rospointers(T::Type{<:Nested}, definition, offset::Int = 0)
    def = definition(msgname(T))
    layout = clayout(def, definition)
    return reduce(vcat, (rospointers(f.type, definition, offset + l.offset) for (f, l) in zip(def.fields, layout.fields)); init = Pair{Int, NamedTuple}[])
end

# The sequences and strings in a value of the isbits type `T`, recursively through its fields, as pairs of their offset and the type of their elements, in order of their offset.
function pointees(T::Type)
    E = sequenceeltype(T)
    isnothing(E) || return Pair{Int, Type}[0 => E]
    result = Pair{Int, Type}[]
    # Each element of a large array has the same type, so compute its sequences and strings once.
    inner = IdDict{Type, Vector{Pair{Int, Type}}}()
    for i in 1:fieldcount(T)
        F = fieldtype(T, i)
        offset = Int(fieldoffset(T, i))
        append!(result, (offset + o => P for (o, P) in get!(() -> pointees(F), inner, F)))
    end
    return result
end

# Return the size and alignment of a field of type `T` in C. Julia lays out the other types like C, including sequences, which are a data pointer, a size and a capacity regardless of their bound.
csize(T::Type, definition) = sizeof(T), Base.datatype_alignment(T)
function csize(T::Type{<:Nested}, definition)
    layout = clayout(definition(msgname(T)), definition)
    return layout.size, layout.alignment
end
function csize(::Type{SVector{N, T}}, definition) where {N, T}
    size, alignment = csize(T, definition)
    return N * size, alignment
end

"""
    check_layout(T::DataType, expected::Tuple, alignment::Int)

Throw an `ArgumentError` unless `T` has the memory layout of the C struct of its ROS message.

`expected` holds a named tuple `(; offset, size)` for each field of `T`. It also holds `rosfields`, the ROS field names, if they differ from the Julia field name, and `pointers`, the sequences and strings of the ROS fields, recursively through nested messages and arrays, as pairs of their offset within the field and the `(; size, alignment, pointers)` of their elements, sorted by offset. `@importrosmsg` calls this after defining a type, so that a field override cannot change the layout unnoticed, neither of the struct nor of the elements its sequences and strings point to.

```jldoctest
julia> struct Stamp; sec::Int32; nanosec::UInt32; end

julia> ROSMessages.rosname(::Type{Stamp}) = "builtin_interfaces/msg/Time";

julia> ROSMessages.check_layout(Stamp, ((offset = 0, size = 4), (offset = 4, size = 4)), 4)

julia> struct WideStamp; sec::Int64; nanosec::UInt32; end

julia> ROSMessages.rosname(::Type{WideStamp}) = "builtin_interfaces/msg/Time";

julia> ROSMessages.check_layout(WideStamp, ((offset = 0, size = 4), (offset = 4, size = 4)), 4)
ERROR: ArgumentError: field `sec` of `WideStamp` (ROS builtin_interfaces/msg/Time: sec) has type Int64 of 8 bytes instead of 4 bytes.
[...]

julia> struct Bytes; data::Sequence{UInt16}; end

julia> ROSMessages.rosname(::Type{Bytes}) = "p/msg/Bytes";

julia> ROSMessages.check_layout(Bytes, ((offset = 0, size = 24, pointers = (0 => (size = 1, alignment = 1, pointers = ()),)),), 8)
ERROR: ArgumentError: field `data` of `Bytes` (ROS p/msg/Bytes: data) has elements of type UInt16 of 2 bytes instead of 1 bytes.
[...]
```
"""
function check_layout(T::DataType, expected::Tuple, alignment::Int)
    ros = rosname(T)
    for (i, item) in enumerate(expected)
        rosfields = get(item, :rosfields, fieldname(T, i))
        F = fieldtype(T, i)
        field = "field `$(fieldname(T, i))` of `$T` (ROS $ros: $rosfields)"
        notisbits(what, X) = ArgumentError(string(field, " has ", what, X, ", which is not an isbits type.",
            ismutabletype(X) && applicable(rosname, X) ? " Import the ROS type of `$X` a second time as an immutable type with a different name." : ""))
        isbitstype(F) || throw(notisbits("type ", F))
        fieldoffset(T, i) == item.offset || throw(ArgumentError("$field has offset $(Int(fieldoffset(T, i))) instead of $(item.offset) bytes."))
        sizeof(F) == item.size || throw(ArgumentError("$field has type $F of $(sizeof(F)) bytes instead of $(item.size) bytes."))
        check_pointers(F, get(item, :pointers, ()), field, notisbits)
    end
    lastfield = last(expected)
    size = cld(lastfield.offset + lastfield.size, alignment) * alignment
    sizeof(T) == size || throw(ArgumentError("`$T` has $(sizeof(T)) bytes instead of the $size bytes of ROS $ros."))
    Base.datatype_alignment(T) == alignment ||
        throw(ArgumentError("`$T` has alignment $(Base.datatype_alignment(T)) instead of $alignment bytes for ROS $ros."))
    return nothing
end

# Throw unless each sequence or string in a value of type `F` points to elements with the layout of the ROS `pointers` at its offset (see `rospointers`), and so on for the sequences and strings in those elements.
function check_pointers(F::Type, pointers, field::AbstractString, notisbits)
    # Both lists are sorted by offset, so one pass finds each match.
    i = 1
    for (offset, E) in pointees(F)
        while i <= length(pointers) && first(pointers[i]) < offset
            i += 1
        end
        i <= length(pointers) && first(pointers[i]) == offset || throw(ArgumentError(
            "$field has type $F, which points to elements of type $E at byte $offset, where the ROS field holds neither a sequence nor a string."))
        element = last(pointers[i])
        isbitstype(E) || throw(notisbits("elements of type ", E))
        sizeof(E) == element.size || throw(ArgumentError("$field has elements of type $E of $(sizeof(E)) bytes instead of $(element.size) bytes."))
        Base.datatype_alignment(E) == element.alignment ||
            throw(ArgumentError("$field has elements of type $E with alignment $(Base.datatype_alignment(E)) instead of $(element.alignment) bytes."))
        check_pointers(E, element.pointers, field, notisbits)
    end
    return nothing
end
