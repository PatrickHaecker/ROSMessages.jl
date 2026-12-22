"""
    rosname(T::Type)

Return the ROS name of the message type `T`.

`@importrosmsg` defines a method for each type it generates, so the ROS name identifies a Julia type independently of its Julia name.

```jldoctest
julia> @importrosmsg std_msgs/Header as Stamped

julia> ROSMessages.rosname(Stamped)
"std_msgs/msg/Header"

julia> ROSMessages.rosname(Empty)
"std_msgs/msg/Empty"
```
"""
function rosname end
rosname(::Type{Empty}) = "std_msgs/msg/Empty"

"""
    typesupport(T::Type)

Return the type support handle of the C library for the message type `T`, which `rcl` needs to create publishers and subscriptions.

```julia
julia> @importrosmsg std_msgs/Header

julia> ROSMessages.typesupport(Header) != C_NULL
true
```
"""
function typesupport end

"""
    service_typesupport(Request::Type)

Return the type support handle of the C library for the ROS service whose request type is `Request`.

```julia
julia> @importrosmsg example_interfaces/srv/AddTwoInts

julia> ROSMessages.service_typesupport(AddTwoInts_Request) != C_NULL
true
```
"""
function service_typesupport end

"""
    init!(x)

Initialize the mutable message `x` with the C `init` function of its ROS type, which allocates its strings and sequences and applies the ROS defaults.

```julia
julia> @importrosmsg mutable std_msgs/String as Str

julia> x = Str(); ROSMessages.init!(x); (x.data.size, x.data.capacity)
(0x0000000000000000, 0x0000000000000001)
```
"""
function init! end

"""
    fini!(x)

Free the memory of the mutable message `x` that C allocated, with the C `fini` function of its ROS type.

```julia
julia> @importrosmsg mutable std_msgs/String as Str

julia> x = Str(); ROSMessages.init!(x); ROSMessages.fini!(x); x.data.capacity
0x0000000000000000
```
"""
function fini! end

const IMPORT_SYNTAX = """
    @importrosmsg [mutable|immutable] ros_package/[msg/|srv/]MsgName [as TypeName[{T, …}][ <: Supertype]] [in "file.jl"] [begin
    $(indent(OVERRIDE_SYNTAX))
        …
    end]"""

"""
    TypeSpec(name, typename, mutable, params, supertype, overrides)
    TypeSpec(name::MsgName)

Describe the Julia type to define for the ROS type `name`: its name with type parameters and supertype, its mutability and the overrides.

The second form describes a type nested in another message: immutable, named like the message and without overrides.
"""
struct TypeSpec
    name::MsgName
    typename::Symbol
    mutable::Bool
    params::Vector{Any}
    supertype::Any
    overrides::Vector{Override}
end
TypeSpec(name::MsgName) = TypeSpec(name, Symbol(name.name), false, Any[], nothing, Override[])

# The request and response of the service described by `t`, each with the overrides of `t` for its part.
parts(t::TypeSpec) = map((:Request, :Response)) do part
    overrides = Override[o for o in t.overrides if o.part === part]
    return TypeSpec(MsgName(t.name.package, "srv", "$(t.name.name)_$part"), Symbol(t.typename, :_, part), t.mutable, Any[], nothing, overrides)
end

"""
    ImportSpec(type::TypeSpec, file, source)

Hold what an `@importrosmsg` call requests: the type (the service itself for a `srv`), the absolute path of the file to generate (`nothing` to define the types directly), and the file of the call.
"""
struct ImportSpec
    type::TypeSpec
    file::Union{String, Nothing}
    source::String
end

"""
    ImportSpec(args::Tuple, source::LineNumberNode)

Parse the arguments `args` of an `@importrosmsg` call at `source`.

```jldoctest
julia> spec = ROSMessages.ImportSpec((:immutable, :(sensor_msgs/PointCloud2), :as, :(PointCloud2{T} <: AbstractVector{T})), LineNumberNode(1, :none));

julia> spec.type.name, spec.type.mutable, spec.type.typename, spec.type.params, spec.type.supertype
(ROSMessages.MsgName("sensor_msgs", "msg", "PointCloud2"), false, :PointCloud2, Any[:T], :(AbstractVector{T}))

julia> ROSMessages.ImportSpec((:(std_msgs/Header), :as, :(Stamped in "gen/Stamped.jl")), LineNumberNode(1, Symbol("/src/messages.jl"))).file
"/src/gen/Stamped.jl"

julia> ROSMessages.ImportSpec((:(std_msgs/Header), :in, "gen/Header.jl"), LineNumberNode(1, :none))
ERROR: ArgumentError: none:1: `@importrosmsg` needs the form
[...]
```
"""
function ImportSpec(args::Tuple, source::LineNumberNode)
    syntax() = ArgumentError("$(source.file):$(source.line): `@importrosmsg` needs the form\n$IMPORT_SYNTAX")
    args = Any[args...]
    isempty(args) && throw(syntax())
    # Explicit imports are mutable by default, as they typically type a message, which C writes in place.
    mutable = true
    if args[1] isa Symbol
        args[1] in (:mutable, :immutable) || throw(syntax())
        mutable = popfirst!(args) === :mutable
    end
    isempty(args) && throw(syntax())
    ros, file = split_file(popfirst!(args), source)
    name = parse_rosname(ros, syntax)
    typename, params, supertype = Symbol(name.name), Any[], nothing
    if !isempty(args) && args[1] === :as
        popfirst!(args)
        !isempty(args) && isnothing(file) || throw(syntax())
        target, file = split_file(popfirst!(args), source)
        typename, params, supertype = parse_typename(target, syntax)
    end
    overrides = Override[]
    if !isempty(args)
        block = popfirst!(args)
        isexpr(block, :block) && isempty(args) || throw(syntax())
        overrides = [Override(x) for x in block.args if !(x isa LineNumberNode)]
    end
    caller = string(source.file)
    path = isnothing(file) ? nothing : normpath(joinpath(dirname(caller), file))
    return ImportSpec(TypeSpec(name, typename, mutable, params, supertype, overrides), path, caller)
end

# Split `x in "file.jl"`, which also parses as a comparison chain after `T <: S`.
function split_file(x, source::LineNumberNode)
    isexpr(x, :call, 3) && x.args[1] === :in && return x.args[2], generatedpath(x.args[3], source)
    isexpr(x, :comparison, 5) && x.args[2] === :<: && x.args[4] === :in && return Expr(:<:, x.args[1], x.args[3]), generatedpath(x.args[5], source)
    return x, nothing
end

function generatedpath(x, source::LineNumberNode)
    x isa String || throw(ArgumentError("$(source.file):$(source.line): `in` needs to be followed by a literal file name."))
    return x
end

function parse_rosname(x, syntax)
    parts = Any[]
    while isexpr(x, :call, 3) && x.args[1] === :/
        pushfirst!(parts, x.args[3])
        x = x.args[2]
    end
    pushfirst!(parts, x)
    length(parts) in (2, 3) && all(p -> p isa Symbol, parts) || throw(syntax())
    interface = length(parts) == 3 ? string(parts[2]) : "msg"
    interface in ("msg", "srv") || throw(ArgumentError("The interface kind needs to be `msg` or `srv`, not `$interface`."))
    checkpackage(string(parts[1]))
    checkmessage(string(parts[end]))
    return MsgName(string(parts[1]), interface, string(parts[end]))
end

function parse_typename(x, syntax)
    supertype = nothing
    if isexpr(x, :<:, 2)
        x, supertype = x.args
    end
    x isa Symbol && return x, Any[], supertype
    isexpr(x, :curly) && x.args[1] isa Symbol || throw(syntax())
    return x.args[1], x.args[2:end], supertype
end

"""
    ImportContext(caller::Module, source = nothing)

Collect the code generated for one import into `caller`, retaining its source location for nested macro calls, and the ROS types it requests, as opposed to the nested ones.
"""
struct ImportContext
    caller::Module
    source::Union{LineNumberNode, Nothing}
    exprs::Vector{Any}
    definitions::Dict{MsgName, Definition}
    defined::Vector{MsgName}
    bindings::Set{Symbol}
    imports::Vector{MsgName}
end
ImportContext(caller::Module, source::Union{LineNumberNode, Nothing} = nothing) =
    ImportContext(caller, source, Any[], Dict{MsgName, Definition}(), MsgName[], Set{Symbol}(), MsgName[])

definition!(s::ImportContext, name::MsgName) = get!(() -> read_definition(name), s.definitions, name)

isrostype(T, name::MsgName) = T isa Type && applicable(rosname, T) && rosname(T) == string(name)

"""
    imported(caller::Module, name::MsgName, mutable::Bool)

Return the expression of the type with this mutability that an earlier import defined in `caller` for the ROS type `name`, under any Julia name, or `nothing`.

The `rosname` methods record the imports, so precompiled modules keep them. A type that ROSMessages predefines, like `Empty`, counts as imported. Imports are top-level statements, so every earlier import is defined when the next one is expanded.

```jldoctest
julia> @importrosmsg immutable std_msgs/Header as Stamped

julia> ROSMessages.imported(@__MODULE__, ROSMessages.MsgName("std_msgs", "msg", "Header"), false)
:Stamped

julia> isnothing(ROSMessages.imported(@__MODULE__, ROSMessages.MsgName("std_msgs", "msg", "Header"), true))
true

julia> ROSMessages.imported(@__MODULE__, ROSMessages.MsgName("std_msgs", "msg", "Empty"), false)
:(ROSMessages.Empty)
```
"""
function imported(caller::Module, name::MsgName, mutable::Bool)
    for m in methods(rosname)
        sig = Base.unwrap_unionall(m.sig)
        length(sig.parameters) == 2 || continue
        P = Base.unwrap_unionall(sig.parameters[2])
        Base.isType(P) || continue
        T = P.parameters[1]
        T isa TypeVar && (T = T.ub)
        T isa Union{DataType, UnionAll} && parentmodule(T) in (caller, ROSMessages) || continue
        ismutabletype(Base.unwrap_unionall(T)) == mutable && rosname(T) == string(name) || continue
        parentmodule(T) === ROSMessages || isdefined(caller, nameof(T)) && getglobal(caller, nameof(T)) === T || continue
        return typeexpr(T)
    end
    return nothing
end

"""
    reference!(s::ImportContext, name::MsgName)

Return the expression of the Julia type of the nested message `name`, defining it as an immutable type named like the message if the caller has no immutable type for it yet.

A nested type needs to be immutable, as C stores it inline, which Julia only does for immutable types.
"""
function reference!(s::ImportContext, name::MsgName)
    # Only nested types are referenced, which are named like the message, as ROS messages cannot contain themselves.
    name in s.defined && return Symbol(name.name)
    existing = imported(s.caller, name, false)
    isnothing(existing) || return existing
    typename = Symbol(name.name)
    if isdefined(s.caller, typename)
        T = getglobal(s.caller, typename)
        isrostype(T, name) && throw(ArgumentError("$name is nested in another message, so it needs an immutable type, but `$typename` is its mutable import. Import it a second time with `@importrosmsg immutable $(name.package)/$(name.interface)/$(name.name) as OtherName` before."))
        throw(ArgumentError("$name would be defined as `$typename`, but `$typename` already refers to $T in $(s.caller). Import $name first under another name with `@importrosmsg immutable $(name.package)/$(name.interface)/$(name.name) as OtherName`."))
    end
    return define!(s, TypeSpec(name))
end

"""
    import_type!(s::ImportContext, t::TypeSpec)

Define the Julia type described by `t` unless the caller has it already, and return its name.
"""
function import_type!(s::ImportContext, t::TypeSpec)
    (; name, typename, mutable) = t
    push!(s.imports, name)
    isdefined(s.caller, typename) || return define!(s, t)
    T = getglobal(s.caller, typename)
    isrostype(T, name) || throw(ArgumentError("`$typename` already refers to $T in $(s.caller), so $name cannot be imported under this name. Import it under another name with `as`."))
    ismutabletype(Base.unwrap_unionall(T)) == mutable || throw(ArgumentError(string("`$typename` already is the ", mutable ? "immutable" : "mutable", " import of $name. Import $name ",
        mutable ? "mutable" : "immutable", " a second time under another name with `as`.")))
    return typename
end

function import!(s::ImportContext, t::TypeSpec)
    if t.name.interface == "msg"
        for o in t.overrides
            isnothing(o.part) || throw(override_error(o.source, "Only the overrides of a service start with `$(o.part).`, but $(t.name) is a message."))
        end
        return import_type!(s, t)
    end
    isempty(t.params) && isnothing(t.supertype) || throw(ArgumentError("Type parameters and supertypes are not supported for services, yet."))
    for o in t.overrides
        isnothing(o.part) && throw(override_error(o.source, "An override of a service needs to start with `Request.` or `Response.` for the part it overrides."))
    end
    specs = parts(t)
    # Existing parts need no definition, which may not even be installed.
    all(p -> isdefined(s.caller, p.typename), specs) || servicegroups!(s, specs)
    names = map(p -> import_type!(s, p), specs)
    # The groups of both parts and their `groupmessage` methods precede both structs, so an override of either part can use the groups of the other.
    isgroupcode(ex) = isgroupdefinition(ex) || isgroupmessage(ex)
    s.exprs[:] = [filter(isgroupcode, s.exprs); filter(!isgroupcode, s.exprs)]
    return names
end

# Rename each group of a part of a service that no override renames and whose name the other part also defines, like `MODE` to `MODE_REQUEST` and `MODE_RESPONSE`.
function servicegroups!(s::ImportContext, specs)
    groups = map(specs) do p
        # An existing part is reused and defines no groups.
        isdefined(s.caller, p.typename) && return ConstantGroup[], Set{Int}()
        def = definition!(s, p.name)
        _, constants, renames = splitoverrides(def, p.overrides)
        gs = constantgroups(def, first(constantproperties(s, p.typename, def, constants)))
        renamed = renamegroups!(gs, def, renames)
        return gs, renamed
    end
    source = something(s.source, LineNumberNode(0))
    for (i, p) in enumerate(specs)
        gs, renamed = groups[i]
        others = Set(g.name for g in first(groups[3 - i]))
        done = Set{Symbol}()
        for (j, g) in enumerate(gs)
            (j in renamed || !(g.name in others) || g.name in done) && continue
            push!(done, g.name)
            target = Symbol(g.name, '_', uppercase(last(split(p.name.name, '_'))))
            push!(p.overrides, Override([g.prefix], target, target, nothing, nothing, source, selectortypename(g), nothing))
        end
    end
    return nothing
end

function define!(s::ImportContext, t::TypeSpec)
    # `typecode` defines the nested types first, so their code precedes this type's code.
    t.typename in s.bindings && throw(ArgumentError("`$(t.typename)` is already defined by this import."))
    push!(s.bindings, t.typename)
    append!(s.exprs, typecode(s, t))
    push!(s.defined, t.name)
    return t.typename
end

function ccall_expr(library::String, symbol::String, args::Vector, rettype)
    call = Expr(:call, Expr(:., library, QuoteNode(Symbol(symbol))), args...)
    return Expr(:macrocall, Expr(:., :Base, QuoteNode(Symbol("@ccall"))), nothing, Expr(:(::), call, rettype))
end

# Keep the type of a constant, which a plain number literal would lose.
literal(value::String, ::Type) = value
literal(value, T::Type) = :($(typeexpr(T))($value))

function type_binding(caller::Module, x)
    if x isa Symbol
        isdefined(caller, x) && return getglobal(caller, x)
        isdefined(Base, x) && return getfield(Base, x)
        isdefined(Core, x) && return getfield(Core, x)
    elseif x isa QuoteNode
        return x.value
    elseif x isa GlobalRef
        return getfield(x.mod, x.name)
    elseif isexpr(x, :., 2) && x.args[2] isa QuoteNode
        parent = type_binding(caller, x.args[1])
        parent isa Module && isdefined(parent, x.args[2].value) && return getfield(parent, x.args[2].value)
    end
    return nothing
end

# Whether `T` can be the base type of an enum or bit flag group. `Bool` is excluded, so ROS `bool` constants stay plain constants.
isgroupbasetype(T) = T isa DataType && isprimitivetype(T) && T <: Integer && T !== Bool

function groupbasetype(caller::Module, override_type, original_type::Type)
    T = isnothing(override_type) ? original_type : type_binding(caller, override_type)
    return isgroupbasetype(T) ? T : nothing
end

"""
    isbitflaggroup(values::AbstractVector{<:Integer})

Return whether the constant `values` are bit flags rather than enum values.

They are if their element type is unsigned and the values are distinct, each zero or a power of two, and not consecutive, so `0, 1, 2, 4, 8` are bit flags. Consecutive values like `0, 1, 2` fit both readings and stay enum values.

```jldoctest; setup = :(using ROSMessages: isbitflaggroup)
julia> isbitflaggroup(UInt16[0, 1, 2, 4, 8]), isbitflaggroup(UInt8[0, 1, 2])
(true, false)
```
"""
function isbitflaggroup(values::AbstractVector{T}) where T <: Integer
    T <: Unsigned && !isempty(values) && allunique(values) && all(v -> iszero(v) || ispow2(v), values) || return false
    lo, hi = extrema(values)
    return hi - lo != length(values) - 1
end

# A constant as a property of its message type after its override, with the parsed ROS value, the line and, if the constant can be part of a group, the base type and its expression.
struct ConstantProperty
    name::Symbol
    value::Any
    rosvalue::Any
    line::Int
    basetype::Union{DataType, Nothing}
    basetypeexpr::Union{Symbol, Expr, GlobalRef, QuoteNode, Nothing}
end

# An enum or bit flag group: the name inferred for it, which overrides and field names refer to, its module name, the expression of the base type `T`, the indices of its constants with their member names and values, the fields holding its values (see `linkedfields`), and whether a comment names these fields.
struct ConstantGroup{T <: Integer}
    prefix::Symbol
    name::Symbol
    basetypeexpr::Union{Symbol, Expr, GlobalRef, QuoteNode}
    bitflags::Bool
    members::Vector{Int}
    variants::Vector{Pair{Symbol, T}}
    fields::Vector{Int}
    explicit::Bool
end

firstword(name::Symbol) = first(split(String(name), '_'))

# Whether two constant names have different prefixes, like `SPHERE_RADIUS` and `CYLINDER_HEIGHT`, so that the second starts a new group even with an equal value.
differentprefixes(a::Symbol, b::Symbol) = contains(String(a), '_') && contains(String(b), '_') && firstword(a) != firstword(b)

# Whether `name` with the value of the last of the constant `names` continues their block as an alias. It does unless both names have prefixes and these differ, where a block with a common prefix, like `POWER_STATE` of `POWER_STATE_OFF` and `POWER_STATE_ON`, needs that prefix, so `POWER_HEALTH_OK` starts a new block.
function continuesalias(names::AbstractVector{Symbol}, name::Symbol)
    prefix = length(names) >= 2 ? commonprefix(names) : nothing
    isnothing(prefix) && return !differentprefixes(last(names), name)
    return !contains(String(name), '_') || startswith(String(name), prefix * "_")
end

# The longest run of leading words, separated by `_`, that all `names` share and that leaves each a suffix, or `nothing`.
function commonprefix(names::AbstractVector{Symbol})
    words = [split(String(name), '_') for name in names]
    n = 0
    while all(w -> length(w) > n + 1 && w[n+1] == words[1][n+1], words)
        n += 1
    end
    return n == 0 ? nothing : join(words[1][1:n], '_')
end

"""
    constantgroups(def::Definition, properties)

Return the enum and bit flag groups of the constant `properties` of `def`.

The constants of a group follow each other in the `.msg` file without a field between them, have the same integer type and increasing values. An equal value continues the group as an alias unless both names have different prefixes, so `MODIFY=0` after `ADD=0` is an alias, but `CYLINDER_HEIGHT=0` after `SPHERE_RADIUS=0` starts a new group, and so does `POWER_HEALTH_OK=1` after `POWER_STATE_OFF=0` and `POWER_STATE_ON=1`, which share the longer prefix `POWER_STATE`. At least two such constants form a group named by their common prefix, like `STATUS` for `STATUS_FIX` and `STATUS_NO_FIX`, or else, in capitals, by the first field holding their values (see `linkedfields`), like `LEVEL` for `OK` and `WARN` before `byte level`. Constants whose group name would be one of their member names form no group.
"""
function constantgroups(def::Definition, properties::AbstractVector{ConstantProperty})
    usable(p) = !isnothing(p.basetype) && p.rosvalue isa Integer && typemin(p.basetype) <= p.rosvalue <= typemax(p.basetype)
    function continues(block, p)
        q = properties[last(block)]
        return q.basetype === p.basetype && !any(f -> q.line < f.line < p.line, def.fields) &&
            (p.rosvalue > q.rosvalue || p.rosvalue == q.rosvalue && continuesalias([properties[i].name for i in block], p.name))
    end
    blocks = Vector{Int}[]
    for (i, p) in enumerate(properties)
        usable(p) || continue
        if !isempty(blocks) && last(last(blocks)) == i - 1 && continues(last(blocks), p)
            push!(last(blocks), i)
        else
            push!(blocks, [i])
        end
    end
    groups = ConstantGroup[]
    for members in blocks
        length(members) >= 2 || continue
        T = properties[first(members)].basetype
        names = [properties[i].name for i in members]
        prefix = commonprefix(names)
        fields, explicit = linkedfields(def, properties, members, blocks)
        isnothing(prefix) && isempty(fields) && continue
        variants = Pair{Symbol, T}[(isnothing(prefix) ? name : Symbol(chopprefix(String(name), "$(prefix)_"))) => convert(T, properties[i].rosvalue)
            for (i, name) in zip(members, names)]
        groupname = isnothing(prefix) ? Symbol(uppercase(String(def.fields[first(fields)].name))) : Symbol(prefix)
        # EnumX and BitFlags cannot define a member named like its module.
        any(v -> first(v) === groupname, variants) && continue
        push!(groups, ConstantGroup(groupname, groupname, properties[first(members)].basetypeexpr, isbitflaggroup(last.(variants)), members, variants, fields, explicit))
    end
    return groups
end

# The indices of the fields of `def` holding the values of the constant `properties` at `members`, and whether a comment names them: the fields of their type that the comment above them starts with, like `# a, b and c codes`, else the fields of their type whose comments name one of them in their first all-uppercase word, else the field directly after or before them, else the only field of their type if they are the only block of that type.
function linkedfields(def::Definition, properties::AbstractVector{ConstantProperty}, members::AbstractVector{Int}, blocks::AbstractVector{<:AbstractVector{Int}})
    T = properties[first(members)].basetype
    fits(f) = f.line > 0 && fieldeltype(f.type) === T
    list = match(r"^\s*([a-z][a-z0-9_]*(?:(?:\s*,\s*|,?\s+and\s+)[a-z][a-z0-9_]*)*)", def.constants[first(members)].comment)
    listed = isnothing(list) ? Union{Int, Nothing}[] :
        [findfirst(f -> f.line > 0 && String(f.name) == name, def.fields) for name in split(list[1], r"\s*,\s*|,?\s+and\s+")]
    # A comment starting with a field name lists fields, of which those of the constants' type hold their values.
    if !isempty(listed) && !isnothing(first(listed))
        linked = unique(Int[i for i in listed if !isnothing(i) && fits(def.fields[i])])
        isempty(linked) || return linked, true
    end
    names = [String(def.constants[i].name) for i in members]
    named = findall(f -> fits(f) && commentword(f) in names, def.fields)
    isempty(named) || return named, true
    i = adjacentfield(def, properties, members)
    isnothing(i) || return [i], false
    candidates = findall(fits, def.fields)
    others = count(b -> b != members && length(b) >= 2 && properties[first(b)].basetype === T, blocks)
    return length(candidates) == 1 && others == 0 ? candidates : Int[], false
end

# The first all-uppercase word of the comment of the field `f`, or `nothing`.
function commentword(f::Field)
    m = match(r"\b[A-Z][A-Z0-9_]*[A-Z0-9]\b", f.comment)
    return isnothing(m) ? nothing : m.match
end

# The index of the field of `def` directly after, or else before, the constant `properties` at `members`, with only comments between, if it holds values of their type.
function adjacentfield(def::Definition, properties::AbstractVector{ConstantProperty}, members::AbstractVector{Int})
    T = properties[first(members)].basetype
    lo, hi = properties[first(members)].line, properties[last(members)].line
    # ROS adds a field to a message without fields, which has no line.
    after = findfirst(f -> f.line > hi, def.fields)
    before = findlast(f -> 0 < f.line < lo, def.fields)
    for i in (after, before)
        isnothing(i) && continue
        f = def.fields[i]
        a, b = minmax(f.line, i == after ? hi : lo)
        fieldeltype(f.type) === T && !any(p -> a < p.line < b, properties) && return i
    end
    return nothing
end

# The name of the type in the module of `group`, `T` unless the module or a member has that name.
grouptypename(group::ConstantGroup) = grouptypename(group.name, group.variants)
function grouptypename(name::Symbol, variants::AbstractVector{<:Pair})
    typename = :T
    while typename === name || any(v -> first(v) === typename, variants)
        typename = Symbol(typename, "_")
    end
    return typename
end

# The type name that selects `group` in `@override GROUP.T as NEW_NAME`, which is the name of its type before any rename.
selectortypename(group::ConstantGroup) = grouptypename(group.prefix, group.variants)

# The expression of the type of `group` in the module importing it, like `STATUS.T`.
grouptype(group::ConstantGroup) = Expr(:., group.name, QuoteNode(grouptypename(group)))

# The expression of `value` as a value of the type of `group`: the member with that value, or else the bits of `value`.
function groupvalue(group::ConstantGroup{B}, value::Integer) where B
    i = findfirst(v -> last(v) == value, group.variants)
    isnothing(i) && return :(reinterpret($(grouptype(group)), $(literal(value, B))))
    return Expr(:., group.name, QuoteNode(first(group.variants[i])))
end

# Return the type and default expressions of a field of type `T` whose integers have the type of their constant `group`.
groupfield(T::Type{<:Integer}, group::ConstantGroup, default::Union{Integer, Nothing}) =
    grouptype(group), groupvalue(group, juliadefault(T, default, nothing))
function groupfield(::Type{SVector{N, T}}, group::ConstantGroup, default::Union{AbstractVector{<:Integer}, Nothing}) where {N, T}
    type = :(ROSMessages.SVector{$N, $(grouptype(group))})
    isnothing(default) && return type, :(fill($(groupvalue(group, zero(T))), $type))
    return type, :($type($((groupvalue(group, v) for v in default)...)))
end
groupfield(::Type{Sequence{T}}, group::ConstantGroup, _) where T = :(ROSMessages.Sequence{$(grouptype(group))}), :(ROSMessages.Sequence{$(grouptype(group))}())

"""
    juliafields(def::Definition, fieldoverrides, reference, groups)

Return the [`JuliaField`](@ref)s of `def` with `fieldoverrides` (see [`splitoverrides`](@ref)) applied.

`reference(name::MsgName)` returns the expression of the Julia type of a nested message, defining it if needed. It is only called for fields whose type is not overridden. `groups` maps the index of a field to its constant group (see [`fieldgroups`](@ref)), whose type replaces the integer type of the field unless an override sets a type, so `uint8 status` becomes `status::STATUS.T`.

```jldoctest
julia> def = ROSMessages.parse_definition("float64 lat\\nfloat64 lon\\nuint8 status", ROSMessages.MsgName("p", "msg", "Fix"));

julia> fieldoverrides, _ = ROSMessages.splitoverrides(def, [ROSMessages.Override(:(@override (lat, lon) as position::Position))]);

julia> fields = ROSMessages.juliafields(def, fieldoverrides, identity, Dict{Int, ROSMessages.ConstantGroup}());

julia> foreach(f -> println(f.name, "::", f.type, " = ", f.default), fields)
position::Position = Position()
status::UInt8 = 0
```
"""
function juliafields(def::Definition, fieldoverrides::AbstractDict{Symbol, Override}, reference, groups::AbstractDict{Int, <:ConstantGroup})
    fields = JuliaField[]
    i = 1
    while i <= length(def.fields)
        f = def.fields[i]
        o = get(fieldoverrides, f.name, Override([f.name], f.name, nothing, nothing, nothing, LineNumberNode(f.line), nothing, nothing))
        if !isnothing(o.type)
            type = o.type
            default = if length(o.rosnames) == 1 && f.type <: Real
                :(ROSMessages.overridedefault($type, $(literal(juliadefault(f.type, f.default, reference), f.type))))
            else
                :($type())
            end
        elseif haskey(groups, i)
            type, default = groupfield(f.type, groups[i], f.default)
        else
            type, default = juliatype(f.type, reference), juliadefault(f.type, f.default, reference)
        end
        push!(fields, JuliaField(o.juliafield, type, something(o.default, default), i:i + length(o.rosnames) - 1))
        i += length(o.rosnames)
    end
    return fields
end

# The type of the values of a field of type `T`: its elements for an array or sequence, else `T`.
fieldeltype(T::Type) = T
fieldeltype(::Type{SVector{N, T}}) where {N, T} = T
fieldeltype(::Type{Sequence{T}}) where T = T

"""
    fieldgroups(def::Definition, groups)

Return the constant group of each field of `def` that has one, by field index.

A group belongs to the fields that a comment names as holding its values (see `linkedfields`), unless an earlier group has them. A group without such fields fits a field whose name contains the group name, ignoring case, that holds values of the group's base type, alone or in an array or sequence, and that has no group yet. Of several fitting groups, the longest name wins, and of several fitting fields, the one closest to the group's constants. A group that fits no field belongs to the other fields holding its values that have no group yet.
"""
function fieldgroups(def::Definition, groups::AbstractVector{<:ConstantGroup})
    result = Dict{Int, ConstantGroup}()
    for g in groups, i in g.fields
        g.explicit && !haskey(result, i) && (result[i] = g)
    end
    unlinked = filter(g -> !any(h -> h === g, values(result)), groups)
    fits(g::ConstantGroup{B}, f::Field) where B = fieldeltype(f.type) === B && occursin(lowercase(String(g.prefix)), String(f.name))
    candidates = Dict{Int, ConstantGroup}()
    for (i, f) in enumerate(def.fields)
        haskey(result, i) && continue
        fitting = filter(g -> fits(g, f), unlinked)
        isempty(fitting) || (candidates[i] = argmax(g -> length(String(g.prefix)), fitting))
    end
    distance(i, g) = minimum(abs(def.fields[i].line - def.constants[m].line) for m in g.members)
    for g in unique(values(candidates))
        i = argmin(i -> (distance(i, g), i), [i for (i, h) in candidates if h === g])
        result[i] = g
    end
    for g in unlinked, i in g.fields
        any(h -> h === g, values(result)) || haskey(result, i) || (result[i] = g)
    end
    return result
end

"""
    groupmessage(T::Type)

Return the ROS name of the message whose constants form the enum or bit flag type `T`, which a later import of that message checks to reuse the group.
"""
function groupmessage end

enumx_macro() = Expr(:., Expr(:., :ROSMessages, QuoteNode(:EnumX)), QuoteNode(Symbol("@enumx")))
bitflagx_macro() = Expr(:., Expr(:., :ROSMessages, QuoteNode(:BitFlags)), QuoteNode(Symbol("@bitflagx")))
isgroupdefinition(ex) = isexpr(ex, :macrocall, 5) && ex.args[1] in (enumx_macro(), bitflagx_macro())
groupmessage_function() = Expr(:., :ROSMessages, QuoteNode(:groupmessage))
isgroupmessage(ex) = isexpr(ex, :(=), 2) && isexpr(ex.args[1], :call) && ex.args[1].args[1] == groupmessage_function()

# Whether `T` is the type of the enum or bit flag `group`, defined by an earlier import of the ROS type `name`.
function isgrouptype(T::DataType, group::ConstantGroup{B}, name::MsgName) where B
    applicable(groupmessage, T) && groupmessage(T) == string(name) || return false
    return if group.bitflags
        # The name map is sorted by value, which is unique for bit flags.
        T <: BitFlags.BitFlag && applicable(BitFlags.namemap, T) && BitFlags.basetype(T) === B &&
            collect(pairs(BitFlags.namemap(T))) == sort(group.variants; by = last)
    else
        # Unlike the value-to-name map, symbol_map retains aliases and their order.
        T <: Base.Enum && applicable(EnumX.symbol_map, T) && Base.Enums.basetype(T) === B &&
            EnumX.symbol_map(T) == group.variants
    end
end

# Return the definition of `group` and its `groupmessage` method, or `nothing` if an earlier import defined the group.
function groupcode(s::ImportContext, def::Definition, group::ConstantGroup)
    name = group.name
    kind = group.bitflags ? "BitFlags flag" : "EnumX enum"
    type_name = grouptypename(group)
    # A constant of the same name would take a plain `@override GROUP as NEW_NAME`.
    target = any(c -> c.name === group.prefix, def.constants) ? "$(group.prefix).$(selectortypename(group))" : string(group.prefix)
    hint = if def.name in s.imports
        part = def.name.interface == "srv" ? string(last(split(def.name.name, '_')), '.') : ""
        "Rename the group with `@override $part$target as NEW_NAME` in the override block of `@importrosmsg`."
    else
        "$(def.name) is nested in the imported type, so rename the group with `@override $target as NEW_NAME` in an earlier " *
            "`@importrosmsg immutable $(def.name.package)/$(def.name.name)`."
    end
    collision(what) = ArgumentError("$kind `$name` for $(def.name) collides with $what in $(s.caller). $hint")
    name in s.bindings && throw(collision("another binding"))
    if isdefined(s.caller, name)
        existing = getglobal(s.caller, name)
        if existing isa Module && nameof(existing) === name && parentmodule(existing) === s.caller &&
                isdefined(existing, type_name)
            existing_type = getfield(existing, type_name)
            if existing_type isa DataType && parentmodule(existing_type) === existing && isgrouptype(existing_type, group, def.name)
                push!(s.bindings, name)
                return nothing
            end
        end
        throw(collision("an existing binding"))
    end
    push!(s.bindings, name)
    entries = Expr(:block, (Expr(:(=), member, value) for (member, value) in group.variants)...)
    source = if isnothing(s.source)
        constant = def.constants[first(group.members)]
        LineNumberNode(constant.line, Symbol(def.file))
    else
        s.source
    end
    definition = Expr(:macrocall, group.bitflags ? bitflagx_macro() : enumx_macro(), source,
        Expr(:(=), :T, type_name),
        Expr(:(::), name, group.basetypeexpr),
        entries)
    message_definition = Expr(:(=),
        Expr(:call, groupmessage_function(), Expr(:(::), Expr(:curly, :Type, grouptype(group)))),
        string(def.name))
    return definition, message_definition
end

# Return the properties of the constants of `def` with the overridden `constants` applied, and the overrides defining module constants with their values.
function constantproperties(s::ImportContext, typename::Symbol, def::Definition, constants::AbstractVector{<:Tuple{Constant, Override}})
    # The property of the constant `k` with the name `name`, converted to `type` unless that is `nothing`.
    function property(k::Constant, name::Symbol = k.name, type = nothing)
        value = literal(k.value, k.type)
        basetype = groupbasetype(s.caller, type, k.type)
        return ConstantProperty(name, isnothing(type) ? value : :($type($value)), k.value, k.line, basetype,
            isnothing(basetype) ? nothing : something(type, typeexpr(k.type)))
    end
    properties = ConstantProperty[property(k) for k in def.constants]
    moduleconstants = Pair{Override, Any}[]
    for (k, o) in constants
        p = property(k, o.juliafield, o.type)
        if o.target isa Symbol
            push!(moduleconstants, o => p.value)
        else
            isnothing(o.target) || o.target.args[1] === typename ||
                throw(override_error(o.source, "The qualifier of `$(o.target)` needs to be the imported type `$typename`."))
            properties[findfirst(c -> c.name === k.name, def.constants)] = p
        end
    end
    names = [p.name for p in properties]
    allunique(names) || throw(ArgumentError("The constants of $(def.name) would have the duplicate names $(unique(filter(n -> count(==(n), names) > 1, names)))."))
    return properties, moduleconstants
end

# Rename the `groups` of `def` with the `groupoverrides`, each of which renames the first group of its name, and of its type name if given, that no earlier override renamed, and return the indices of the renamed groups.
function renamegroups!(groups::AbstractVector{<:ConstantGroup}, def::Definition, groupoverrides::AbstractVector{Override})
    renamed = Set{Int}()
    for o in groupoverrides
        name = only(o.rosnames)
        matches(g) = g.prefix === name && (isnothing(o.grouptype) || selectortypename(g) === o.grouptype)
        i = findfirst(j -> !(j in renamed) && matches(groups[j]), eachindex(groups))
        if isnothing(i)
            types = unique("`$name.$(selectortypename(g))`" for g in groups if g.prefix === name)
            throw(override_error(o.source, if isempty(types)
                "`$name` is neither a field, a constant nor a constant group of $(def.name)."
            elseif isnothing(o.grouptype)
                "Each constant group `$name` of $(def.name) is already renamed by an earlier override."
            else
                "No constant group `$name` of $(def.name) that is not renamed yet has the type `$name.$(o.grouptype)`, only $(join(types, ", ", " and "))."
            end))
        end
        push!(renamed, i)
        g = groups[i]
        any(v -> first(v) === o.target, g.variants) &&
            throw(override_error(o.source, "The constant group `$name` cannot be named `$(o.target)`, as one of its members has that name."))
        groups[i] = ConstantGroup(g.prefix, o.target, g.basetypeexpr, g.bitflags, g.members, g.variants, g.fields, g.explicit)
    end
    return renamed
end

"""
    constantcode(typename::Symbol, def::Definition, constants; groupoverrides)

Return the code for the constants of `def` with the overridden `constants` (pairs of [`Constant`](@ref) and [`Override`](@ref)) and the renames of constant groups in `groupoverrides` applied: the `definitions` of the enum and bit flag groups with their [`groupmessage`](@ref) methods, which precede the type `typename`, the `code` defining the remaining constants as properties of `typename` and the module constants, which follows the type, and the `groups`.

Without `as` or with `as TypeName.NAME`, an override changes the property. With `as NAME`, it defines the module constant `NAME` and keeps the property.

```jldoctest
julia> def = ROSMessages.parse_definition("uint8 A = 1\\nuint8 B = 2\\nuint8 C = 3\\nfloat64 x", ROSMessages.MsgName("p", "msg", "M"));

julia> constants = [(def.constants[i], ROSMessages.Override(o)) for (i, o) in ((1, :(@override A as M.Alpha::Flag)), (3, :(@override C as GAMMA)))];

julia> foreach(ex -> (ROSMessages.printcode(stdout, ex); println()), ROSMessages.constantcode(:M, def, constants).code)
function Base.getproperty(T::Type{<:M}, s::Symbol)
    s === :Alpha && return Flag(UInt8(0x01))
    s === :B && return UInt8(0x02)
    s === :C && return UInt8(0x03)
    return getfield(T, s)
end
const global GAMMA = UInt8(0x03)

julia> ROSMessages.constantcode(:M, def, [(def.constants[1], ROSMessages.Override(:(@override A as Other.Alpha)))])
ERROR: ArgumentError: none:1: The qualifier of `Other.Alpha` needs to be the imported type `M`.
[...]
```
"""
function constantcode(s::ImportContext, typename::Symbol, def::Definition, constants::AbstractVector{<:Tuple{Constant, Override}};
                      groupoverrides::AbstractVector{Override} = Override[])
    properties, moduleconstants = constantproperties(s, typename, def, constants)
    code = Any[]
    for (o, value) in moduleconstants
        o.target in s.bindings && throw(override_error(o.source, "`$(o.target)` is already defined by this import."))
        isdefined(s.caller, o.target) &&
            throw(override_error(o.source, "`$(o.target)` already refers to $(getglobal(s.caller, o.target)) in $(s.caller), so the module constant needs another name."))
        push!(s.bindings, o.target)
        push!(code, :(global const $(o.target) = $value))
    end
    groups = constantgroups(def, properties)
    renamegroups!(groups, def, groupoverrides)
    definitions = Any[]
    grouped = Set{Int}()
    for group in groups
        groupdefinition = groupcode(s, def, group)
        isnothing(groupdefinition) || append!(definitions, groupdefinition)
        union!(grouped, group.members)
    end
    remaining = [p for (i, p) in enumerate(properties) if !(i in grouped)]
    if !isempty(remaining)
        checks = [:(s === $(QuoteNode(p.name)) && return $(p.value)) for p in remaining]
        pushfirst!(code, Expr(:function, :(Base.getproperty(T::Type{<:$typename}, s::Symbol)), Expr(:block, checks..., :(return getfield(T, s)))))
    end
    return (; definitions, code, groups)
end

function constantcode(typename::Symbol, def::Definition, constants::AbstractVector{<:Tuple{Constant, Override}};
                      groupoverrides::AbstractVector{Override} = Override[])
    s = ImportContext(ROSMessages)
    push!(s.bindings, typename)
    push!(s.imports, def.name)
    return constantcode(s, typename, def, constants; groupoverrides)
end

"""
    ccode(name::MsgName, typename, mutable::Bool)

Return the top-level expressions defining [`rosname`](@ref), [`typesupport`](@ref), [`service_typesupport`](@ref) for a service request, and [`init!`](@ref) and [`fini!`](@ref) for a mutable type, for the Julia type `typename` of the ROS type `name`.

```jldoctest
julia> code = ROSMessages.ccode(ROSMessages.MsgName("std_msgs", "msg", "Header"), :Header, false);

julia> ROSMessages.printcode(stdout, code[1])
ROSMessages.rosname(::Type{<:Header}) = "std_msgs/msg/Header"

julia> length(code), length(ROSMessages.ccode(ROSMessages.MsgName("std_msgs", "msg", "Header"), :Header, true))
(2, 4)
```
"""
function ccode(name::MsgName, typename, mutable::Bool)
    (; package, interface) = name
    code = Any[:(ROSMessages.rosname(::Type{<:$typename}) = $(string(name)))]
    c = "$(package)__$(interface)__$(name.name)"
    typesupport_lib = "lib$(package)__rosidl_typesupport_c"
    push!(code, :(ROSMessages.typesupport(::Type{<:$typename}) = $(ccall_expr(typesupport_lib, "rosidl_typesupport_c__get_message_type_support_handle__$c", [], :(Ptr{Cvoid})))))
    if interface == "srv" && endswith(name.name, "_Request")
        service = chop(name.name; tail = length("_Request"))
        push!(code, :(ROSMessages.service_typesupport(::Type{<:$typename}) = $(ccall_expr(typesupport_lib, "rosidl_typesupport_c__get_service_type_support_handle__$(package)__srv__$service", [], :(Ptr{Cvoid})))))
    end
    # Only a mutable message has a fixed address, which the C functions need to modify it in place.
    if mutable
        generator_lib = "lib$(package)__rosidl_generator_c"
        init = ccall_expr(generator_lib, "$(c)__init", [:(x::Ref{T})], :Bool)
        push!(code, :(ROSMessages.init!(x::T) where T <: $typename = $init || error($("$(c)__init failed"))))
        fini = ccall_expr(generator_lib, "$(c)__fini", [:(x::Ref{T})], :Cvoid)
        push!(code, :(ROSMessages.fini!(x::T) where T <: $typename = $fini))
    end
    return code
end

"""
    bindtype(caller::Module, T::Type, package, interface, name)

Define the C functions of the ROS type `package/interface/name` for the manually defined type `T`, unless `T` has them already.

`T` needs the memory layout of the C struct of the ROS type, which is not checked.

```jldoctest
julia> mutable struct Color; r::Float32; g::Float32; b::Float32; a::Float32; end

julia> ROSMessages.bindtype(@__MODULE__, Color, "std_msgs", "msg", "ColorRGBA"); ROSMessages.rosname(Color)
"std_msgs/msg/ColorRGBA"

julia> ROSMessages.bindtype(@__MODULE__, Color, "std_msgs", "msg", "Header")
ERROR: ArgumentError: `Color` already is the Julia type of std_msgs/msg/ColorRGBA, not of std_msgs/msg/Header.
[...]
```
"""
function bindtype(caller::Module, T::Type, package::AbstractString, interface::AbstractString, name::AbstractString)
    ros = MsgName(package, interface, name)
    if applicable(rosname, T)
        rosname(T) == string(ros) || throw(ArgumentError("`$T` already is the Julia type of $(rosname(T)), not of $ros."))
        return nothing
    end
    Core.eval(caller, Expr(:toplevel, resolved(ccode(ros, T, ismutabletype(T)))...))
    return nothing
end

"""
    typecode(s::ImportContext, t::TypeSpec)

Return the top-level expressions defining the Julia type described by `t`: the enum and bit flag groups of its constants, the struct, the layout check, equality, hashing, the ROS name, the C functions and the other constants.

Defining the struct references its nested types, which `s` defines first if needed. A field gets the type of its constant group (see [`fieldgroups`](@ref)) unless an override sets its type, so the groups precede the struct.
"""
function typecode(s::ImportContext, t::TypeSpec)
    (; name, typename, mutable, params, supertype) = t
    def = definition!(s, name)
    fieldoverrides, constantoverrides, groupoverrides = splitoverrides(def, t.overrides)
    constants = constantcode(s, typename, def, constantoverrides; groupoverrides)
    fields = juliafields(def, fieldoverrides, n -> reference!(s, n), fieldgroups(def, constants.groups))
    layout = clayout(def, n -> definition!(s, n))
    T = isempty(params) ? typename : Expr(:curly, typename, params...)
    head = isnothing(supertype) ? T : Expr(:<:, T, supertype)
    body = Expr(:block, (:($(f.name)::$(f.type) = $(f.default)) for f in fields)...)
    kwdef = mutable ? :(ROSMessages.var"@kwdef!") : :(Base.var"@kwdef")
    concrete = isempty(params) ? typename : Expr(:curly, typename, (isexpr(p, :<:, 2) ? p.args[2] : :Any for p in params)...)
    expected = map(fields) do f
        start, stop = first(f.rosfields), last(f.rosfields)
        rosfields = join((field.name for field in def.fields[f.rosfields]), ", ")
        start_layout = layout.fields[start]
        stop_layout = layout.fields[stop]
        item = Expr(:tuple, Expr(:(=), :offset, start_layout.offset), Expr(:(=), :size, stop_layout.offset + stop_layout.size - start_layout.offset))
        rosfields == string(f.name) || push!(item.args, Expr(:(=), :rosfields, rosfields))
        pointers = reduce(vcat, (rospointers(def.fields[i].type, n -> definition!(s, n), layout.fields[i].offset - start_layout.offset) for i in start:stop))
        isempty(pointers) || push!(item.args, Expr(:(=), :pointers, Tuple(pointers)))
        return item
    end
    # Only a type passing the layout check gets the `rosname` method that marks it as an import, so no later import reuses a rejected type.
    code = Any[constants.definitions; Expr(:macrocall, kwdef, nothing, Expr(:struct, mutable, head, body));
               :(ROSMessages.check_layout($concrete, $(string(name)), $(Expr(:tuple, expected...)), $(layout.alignment)))]
    push!(code, :(Base.:(==)(x::$typename, y::$typename) = ROSMessages.fieldvalues(x) == ROSMessages.fieldvalues(y)))
    push!(code, :(Base.isequal(x::$typename, y::$typename) = isequal(ROSMessages.fieldvalues(x), ROSMessages.fieldvalues(y))))
    push!(code, :(Base.hash(x::$typename, h::UInt) = hash(ROSMessages.fieldvalues(x), hash($(string(name)), h))))
    # One statement per field, as a loop over field indices boxes each value.
    mutable && push!(code, :(function Base.copy!(dst::$typename, src::$typename)
        $((:(setfield!(dst, $(QuoteNode(f.name)), getfield(src, $(QuoteNode(f.name))))) for f in fields)...)
        return dst
    end))
    append!(code, ccode(name, typename, mutable))
    append!(code, constants.code)
    return code
end

"""
    resolve(ex)

Replace each `ROSMessages.name` in `ex` with a `GlobalRef`, so that generated code works in modules without a binding `ROSMessages`.

```jldoctest
julia> ROSMessages.resolve(:(x::ROSMessages.ROSString))
:(x::ROSMessages.ROSString)

julia> ROSMessages.resolve(:(ROSMessages.ROSString)) isa GlobalRef
true
```
"""
function resolve(ex::Expr)
    isexpr(ex, :., 2) && ex.args[1] === :ROSMessages && ex.args[2] isa QuoteNode && return GlobalRef(ROSMessages, ex.args[2].value)
    return Expr(ex.head, Any[resolve(a) for a in ex.args]...)
end
resolve(x) = x

resolved(exprs) = Any[resolve(Base.remove_linenums!(ex)) for ex in exprs]

"""
    importrosmsg(caller::Module, package, interface, name; mutable = true, params = [], supertype = nothing)

Define the Julia type of a ROS message, or the request and response types of a ROS service, in `caller` unless they exist already, and return their names.

This is the function form of [`@importrosmsg`](@ref) for macros of other packages, which import the types while they are expanded. It returns the types that earlier imports defined for the ROS type with this mutability under any name, and names new types like the ROS type.

```jldoctest
julia> @importrosmsg std_msgs/ColorRGBA as Color

julia> ROSMessages.importrosmsg(@__MODULE__, "std_msgs", "msg", "ColorRGBA")
:Color

julia> ROSMessages.importrosmsg(@__MODULE__, "example_interfaces", "srv", "Trigger")
(:Trigger_Request, :Trigger_Response)
```
"""
function importrosmsg(caller::Module, package::AbstractString, interface::AbstractString, name::AbstractString;
                      mutable::Bool = true, params::Vector = Any[], supertype = nothing)
    syntax() = ArgumentError("`$package/$interface/$name` is no valid ROS type.")
    ros = parse_rosname(:($(Symbol(package))/$(Symbol(interface))/$(Symbol(name))), syntax)
    t = TypeSpec(ros, Symbol(name), mutable, params, supertype, Override[])
    existing = map(p -> imported(caller, p.name, mutable), interface == "msg" ? (t,) : parts(t))
    all(!isnothing, existing) && return interface == "msg" ? only(existing) : existing
    s = ImportContext(caller)
    names = import!(s, t)
    isempty(s.exprs) || Core.eval(caller, Expr(:toplevel, resolved(s.exprs)...))
    return names
end

"""
    @importrosmsg ros_package/MsgName
$(indent(IMPORT_SYNTAX))

Define a Julia struct with the memory layout of the C struct of a ROS message, read from its `.msg` file.

The type is mutable unless `immutable` is given, because a message needs a fixed address for C to read and write it. A type contained in another message needs to be immutable, as C stores it inline. A service (`srv/`) defines the two types `TypeName_Request` and `TypeName_Response`. Nested message types are defined as immutable types named like the message, unless the module has an immutable type for them already. `@kwdef` provides keyword and zero-argument constructors with the ROS defaults; a mutable type additionally gets a reconstructor (see [`@kwdef!`](@ref)) and `copy!`.

With `in "file.jl"`, the struct, enum and bit flag declarations are written to that file, relative to the calling file, whenever they change and after the types passed their layout checks. The macro defines the types and methods itself; the generated file is not included.

`@importrosmsg` needs to be a top-level statement of its own, not part of a function, a `let` block or another expression: types, parameters, supertypes and overrides can only use global names, and nested types are found among the types defined by earlier statements.

```jldoctest
julia> @importrosmsg geometry_msgs/Vector3 as Vec begin
           @override (x, y, z) as xyz::NTuple{3, Float64} = (0.0, 0.0, 0.0)
       end

julia> ismutabletype(Vec), Vec()
(true, Vec((0.0, 0.0, 0.0)))

julia> @importrosmsg immutable geometry_msgs/Vector3 as Vec3 begin
           @override x::Float32
       end
ERROR: ArgumentError: field `x` of `Vec3` (ROS geometry_msgs/msg/Vector3: x) has type Float32 of 4 bytes instead of 8 bytes.
[...]
```
"""
macro importrosmsg(args...)
    spec = ImportSpec(args, __source__)
    s = ImportContext(__module__, __source__)
    import!(s, spec.type)
    isempty(s.exprs) && return nothing
    code = resolved(s.exprs)
    if !isnothing(spec.file)
        # Creating the directory now lets an unusable path fail before any type is defined, so a retry defines and writes again.
        isdir(spec.file) && throw(ArgumentError("$(spec.source): `$(spec.file)` is a directory, not a file to generate."))
        mkpath(dirname(spec.file))
        # Writing the file last keeps a failed definition or layout check out of it.
        push!(code, Expr(:call, GlobalRef(ROSMessages, :writefile), spec.file, render(s, spec)))
    end
    return esc(Expr(:block, code..., nothing))
end

# Write `text` to the generated file at `path` unless the file has this content already, which keeps its mtime for tools watching it.
function writefile(path::AbstractString, text::AbstractString)
    isfile(path) && read(path, String) == text && return nothing
    write(path, text)
    return nothing
end

# Write the expressions in `spellings` as spelled there, and drop the `begin` `end` around single-expression bodies, which `print` would write for `f(x) = y` and `x -> y`.
function tidy(ex::Expr, spellings::IdDict)
    haskey(spellings, ex) && return Text(spellings[ex])
    args = Any[tidy(a, spellings) for a in ex.args]
    ex.head in (:(=), :->) && isexpr(args[2], :block, 1) && (args[2] = only(args[2].args))
    return Expr(ex.head, args...)
end
tidy(x, _) = x

# Print structs and enum and bit flag blocks inside macro calls with the usual indentation, which `print` would double.
function printcode(io::IO, ex, spellings::IdDict = IdDict{Any, String}())
    ex = tidy(Base.remove_linenums!(ex), spellings)
    if ex isa Expr && ex.head === :macrocall && length(ex.args) >= 2 && ex.args[2] isa LineNumberNode
        # The parser assigns the generated file's source location when it is included.
        ex.args[2] = nothing
    end
    if isgroupdefinition(ex)
        print(io, Expr(:macrocall, ex.args[1:4]...), " begin")
        foreach(entry -> print(io, "\n    ", entry), ex.args[5].args)
        return print(io, "\nend")
    end
    isexpr(ex, :macrocall, 3) && isexpr(ex.args[3], :struct) || return print(io, ex)
    (mutable, head, body) = ex.args[3].args
    name = ex.args[1]
    print(io, isexpr(name, :., 2) ? "$(name.args[1]).$(name.args[2].value)" : name, mutable ? " mutable struct " : " struct ", head)
    foreach(field -> print(io, "\n    ", field), body.args)
    print(io, "\nend")
end

function render(s::ImportContext, spec::ImportSpec)
    io = IOBuffer()
    sources = unique!(["$(n.package)/$(n.interface)/$(basename(s.definitions[n].file))" for n in s.defined])
    origin = isabspath(spec.source) ? " in $(relpath(spec.source, dirname(spec.file)))" : ""
    println(io, "# This file is generated by `@importrosmsg`", origin, " from ", join(sources, ", "), ".")
    println(io, "# Do not edit it: `@importrosmsg` overwrites it whenever the generated content changes.")
    context = IOContext(io, :module => s.caller)
    spellings = IdDict{Any, String}()
    for o in spec.type.overrides, (ex, istype) in ((isnothing(o.default) ? nothing : something(o.default), false), (o.type, true))
        # A name prints as written anyway, and replacing it would replace every use of that name.
        ex isa Expr || continue
        text = spelling(ex, o, istype)
        isnothing(text) || (spellings[ex] = text)
    end
    for ex in s.exprs
        declaration = isgroupdefinition(ex) || isexpr(ex, :macrocall, 3) && isexpr(ex.args[3], :struct)
        declaration || continue
        println(io)
        printcode(context, ex, spellings)
        println(io)
    end
    return String(take!(io))
end
