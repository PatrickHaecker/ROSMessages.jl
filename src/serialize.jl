# The C struct `rcutils_allocator_t`.
struct Allocator
    allocate::Ptr{Cvoid}
    deallocate::Ptr{Cvoid}
    reallocate::Ptr{Cvoid}
    zero_allocate::Ptr{Cvoid}
    state::Ptr{Cvoid}
end
Allocator() = Allocator(C_NULL, C_NULL, C_NULL, C_NULL, C_NULL)

# The C struct `rcutils_uint8_array_t`, which `rmw_serialized_message_t` is, over bytes it does not own.
struct ByteView
    data::Ptr{UInt8}
    size::Csize_t
    capacity::Csize_t
    allocator::Allocator
end

# The C struct `rcutils_error_string_t`.
struct ErrorString
    str::NTuple{1024, UInt8}
end

function rmw_error(f::String, ::Type{T}, ret::Int32) where T
    e = @ccall "librcutils".rcutils_get_error_string()::ErrorString
    @ccall "librcutils".rcutils_reset_error()::Cvoid
    message = String(collect(Iterators.takewhile(!iszero, e.str)))
    return ErrorException("$f failed for $(rosname(T)) with return code $ret: $message")
end

"""
    SerializedMessage()

Create an empty buffer for a serialized message, laid out like `rmw_serialized_message_t`.

[`serialize!`](@ref) fills the buffer and grows its memory, which C allocates and [`fini!`](@ref) frees. The bytes
are valid until the next `serialize!` or `fini!`, so copy those that have to live longer.
"""
mutable struct SerializedMessage <: AbstractVector{UInt8}
    data::Ptr{UInt8}
    size::Csize_t
    capacity::Csize_t
    allocator::Allocator
    SerializedMessage() = new(Ptr{UInt8}(), 0, 0, @ccall "librcutils".rcutils_get_default_allocator()::Allocator)
end
Base.size(s::SerializedMessage) = (Int(s.size),)
Base.IndexStyle(::Type{SerializedMessage}) = IndexLinear()
@inline Base.getindex(s::SerializedMessage, i::Int) = (@boundscheck checkbounds(s, i); unsafe_load(s.data, i))
Base.pointer(s::SerializedMessage) = s.data

"""
    fini!(s::SerializedMessage)

Free the memory of the buffer `s`, which leaves `s` empty.
"""
function fini!(s::SerializedMessage)
    ret = @ccall "librcutils".rcutils_uint8_array_fini(s::Ref{SerializedMessage})::Cint
    ret == 0 || error("rcutils_uint8_array_fini failed with return code $ret")
    return nothing
end

"""
    serialize!(s::SerializedMessage, x) -> s

Replace the content of the buffer `s` with the message `x` in CDR, as the ROS middleware sends it and rosbag2 stores it.

The bytes start with the 4-byte CDR encapsulation header. The alignment padding between the fields is zero, so equal
messages give equal bytes. `x` is only read, so it may be immutable, and its strings and sequences may point to memory
that Julia owns, as long as that memory is preserved.

```julia
julia> @importrosmsg mutable std_msgs/String as Str

julia> s = ROSMessages.SerializedMessage(); text = "hi";

julia> GC.@preserve text ROSMessages.serialize!(s, Str(ROSString(text))); print(Int.(s))
[0, 1, 0, 0, 3, 0, 0, 0, 104, 105, 0]

julia> ROSMessages.fini!(s)
```
"""
function serialize!(s::SerializedMessage, x::T) where T
    # The middleware skips the padding without writing it, so the buffer is zeroed before. If the buffer grew, its new
    # memory is not zeroed, so the message is serialized again into the zeroed larger buffer.
    capacity = s.capacity
    zero!(s)
    rmw_serialize!(s, x)
    s.capacity == capacity || (zero!(s); rmw_serialize!(s, x))
    return s
end

zero!(s::SerializedMessage) = (s.data == C_NULL || Libc.memset(s.data, 0, s.capacity); nothing)

function rmw_serialize!(s::SerializedMessage, x::T) where T
    ret = @ccall "librmw_implementation".rmw_serialize(x::Ref{T}, typesupport(T)::Ptr{Cvoid}, s::Ref{SerializedMessage})::Int32
    ret == 0 || throw(rmw_error("rmw_serialize", T, ret))
    return nothing
end

"""
    deserialize!(x, data::Ptr{UInt8}, size::Integer) -> x
    deserialize!(x, bytes::Union{DenseVector{UInt8}, SerializedMessage}) -> x

Overwrite the mutable message `x` with the message serialized in the `size` bytes at `data`, or in `bytes`.

`x` needs to be initialized with [`init!`](@ref). C allocates the memory of its strings and sequences, which
[`fini!`](@ref) frees, and a later `deserialize!` into `x` reuses. The bytes are in CDR, starting with the 4-byte
encapsulation header, as [`serialize!`](@ref) writes them. They are only read during the call, so they may live
in memory that C owns, e.g. the current row of an SQLite query.

Throw an `ErrorException` with the error of the ROS middleware if the bytes cannot be deserialized, e.g. because
they end before the message does. Bytes of another message type may deserialize without an error.

```julia
julia> @importrosmsg mutable std_msgs/String as Str

julia> x = Str(); ROSMessages.init!(x);

julia> unsafe_string(ROSMessages.deserialize!(x, UInt8[0, 1, 0, 0, 3, 0, 0, 0, 'h', 'i', 0]).data)
"hi"

julia> ROSMessages.fini!(x)
```
"""
function deserialize!(x::T, data::Ptr{UInt8}, size::Integer) where T
    ismutabletype(T) || throw(ArgumentError("A message is deserialized in place, so it needs to be mutable, but $T is not."))
    bytes = ByteView(data, size, size, Allocator())
    ret = @ccall "librmw_implementation".rmw_deserialize(bytes::Ref{ByteView}, typesupport(T)::Ptr{Cvoid}, x::Ref{T})::Int32
    ret == 0 || throw(rmw_error("rmw_deserialize", T, ret))
    return x
end
deserialize!(x, bytes::Union{DenseVector{UInt8}, SerializedMessage}) = GC.@preserve bytes deserialize!(x, pointer(bytes), length(bytes))

# The C struct `rosidl_type_hash_t`.
struct TypeHash
    version::UInt8
    value::NTuple{32, UInt8}
end

"""
    typehash(T::Type)::Union{Nothing, String}

Return the hash of the type description of the message type `T` as ROS writes it, or `nothing` if the installed ROS has no type hashes.

ROS computes type hashes since Iron. rosbag2 stores them with each topic since Jazzy. A recording whose types changed
has other hashes than the installed types.

```julia
julia> @importrosmsg std_msgs/Header

julia> ROSMessages.typehash(Header)
"RIHS01_f49fb3ae2cf070f793645ff749683ac6b06203e41c891e17701b1cb597ce6a01"
```
"""
function typehash(::Type{T}) where T
    library = Libc.Libdl.dlopen("librosidl_runtime_c"; throw_error = false)
    isnothing(library) && return nothing
    # Before Iron, the type support has no `get_type_hash_func`, and its runtime library no hash functions.
    isnothing(Libc.Libdl.dlsym(library, :rosidl_stringify_type_hash; throw_error = false)) && return nothing
    support = typesupport(T)
    gethash = unsafe_load(Ptr{Ptr{Cvoid}}(support), 4)
    gethash == C_NULL && return nothing
    hash = unsafe_load(ccall(gethash, Ptr{TypeHash}, (Ptr{Cvoid},), support))
    hash.version == 0 && return nothing
    return string("RIHS", string(hash.version; base = 16, pad = 2), '_', bytes2hex(collect(hash.value)))
end
