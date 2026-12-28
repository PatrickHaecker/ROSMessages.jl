const OVERRIDE_SYNTAX = """
    @override ros_field[ as julia_field][::JuliaType][ = default]
    @override (ros_field, next_ros_field, …) as julia_field::JuliaType[ = default]
    @override ROS_CONSTANT[ as [TypeName.]JULIA_CONSTANT][::JuliaType]
    @override CONSTANT_GROUP[.T] as JULIA_NAME
    @override Request.… / @override Response.…  (for a service, any of the above)"""

# Indent each line by four spaces, e.g. to show the syntax as code in a docstring.
indent(s::AbstractString) = replace(s, r"^"m => "    ")

"""
$(indent(OVERRIDE_SYNTAX))

Override a field, constant or constant group of a ROS message in the `begin` `end` block of [`@importrosmsg`](@ref).

A constant outside a constant group is a property of the imported type. `as TypeName.JULIA_CONSTANT` renames that property, while `as JULIA_CONSTANT` additionally defines a module constant. `@override CONSTANT_GROUP as JULIA_NAME` names the module of an enum or bit flag group `JULIA_NAME`, e.g. to import two messages with a group of the same name, with several groups of the same name renamed in their order. If a constant has the name of the group, `CONSTANT_GROUP.T` with the name of the group's type targets the group. For a service, each override starts with `Request.` or `Response.` for the part it overrides, like `@override Request.mode::Mode`. `@importrosmsg` reads these lines itself, so `@override` throws an `ArgumentError` anywhere else.

```jldoctest
julia> @importrosmsg builtin_interfaces/Time as Stamp begin
           @override sec as seconds
       end

julia> fieldnames(Stamp)
(:seconds, :nanosec)

julia> @override sec
ERROR: LoadError: ArgumentError: `@override` is only valid in the override block of `@importrosmsg`.
[...]
```
"""
macro override(xs...)
    throw(ArgumentError("`@override` is only valid in the override block of `@importrosmsg`."))
end

"""
    Override(rosnames, juliafield, target, type, default, source, grouptype, part)

Hold one parsed `@override` line: the ROS fields, constant or constant group it covers, the Julia name, the name after `as` (`nothing` without `as`, a `Symbol`, or `TypeName.NAME` for a constant), the type and default, each `nothing` if not overridden, `T` of `GROUP.T as NAME`, else `nothing`, and the part `:Request` or `:Response` of a service, else `nothing`. A given `default` is wrapped in `Some`, as the default expression `nothing` is valid.

```jldoctest
julia> ROSMessages.Override(:(@override (latitude, longitude) as position::Position = Position(0, 0)))
ROSMessages.Override([:latitude, :longitude], :position, :position, :Position, Some(:(Position(0, 0))), :(#= none:1 =#), nothing, nothing)

julia> ROSMessages.Override(:(@override STATUS_FIX as NavSatStatus.FIX::Flag))
ROSMessages.Override([:STATUS_FIX], :FIX, :(NavSatStatus.FIX), :Flag, nothing, :(#= none:1 =#), nothing, nothing)

julia> ROSMessages.Override(:(@override Request.STATUS.T as FIX_STATUS))
ROSMessages.Override([:STATUS], :FIX_STATUS, :FIX_STATUS, nothing, nothing, :(#= none:1 =#), :T, :Request)

julia> ROSMessages.Override(:(@override frame_id))
ROSMessages.Override([:frame_id], :frame_id, nothing, nothing, nothing, :(#= none:1 =#), nothing, nothing)

julia> ROSMessages.Override(:(@override a b))
ERROR: ArgumentError: none:1: Each `@override` line needs one of these forms:
[...]
```
"""
struct Override
    rosnames::Vector{Symbol}
    juliafield::Symbol
    target::Union{Symbol, Expr, Nothing}
    type::Any
    default::Union{Some, Nothing}
    source::LineNumberNode
    grouptype::Union{Symbol, Nothing}
    part::Union{Symbol, Nothing}
end

override_error(source::LineNumberNode, message::AbstractString) = ArgumentError("$(source.file):$(source.line): $message")
syntax_error(source::LineNumberNode) = override_error(source, "Each `@override` line needs one of these forms:\n$OVERRIDE_SYNTAX")

function Override(ex)
    isexpr(ex, :macrocall) && length(ex.args) >= 3 && ex.args[1] === Symbol("@override") ||
        throw(ArgumentError("Each line of the override block of `@importrosmsg` needs to start with `@override`:\n$OVERRIDE_SYNTAX"))
    source = ex.args[2]::LineNumberNode
    args = ex.args[3:end]
    grouptype = nothing
    if length(args) == 1
        rosnames, type, default = split_declaration(args[1])
        part, rosnames = splitpart(rosnames)
        rosnames = rosfieldnames(rosnames, source)
        target = nothing
        juliafield = first(rosnames)
    elseif length(args) == 3 && args[2] === :as
        part, name = splitpart(args[1])
        if isexpr(name, :., 2)
            # `GROUP.T as NAME` renames a constant group by the name of its type.
            grouptype = qualifiedname(name, source)
            rosnames = [name.args[1]]
            args[3] isa Symbol || throw(syntax_error(source))
        else
            rosnames = rosfieldnames(name, source)
        end
        target, type, default = split_declaration(args[3])
        juliafield = target isa Symbol ? target : qualifiedname(target, source)
    else
        throw(syntax_error(source))
    end
    return Override(rosnames, juliafield, target, type, default, source, grouptype, part)
end

# Split the part `Request` or `Response` of a service off the ROS name `x` of an override, like `Request.mode`, `Request.(a, b)` or `Request.MODE.T`.
function splitpart(x)
    isexpr(x, :., 2) || return nothing, x
    head, tail = x.args
    head in (:Request, :Response) && return head, tail isa QuoteNode ? tail.value : tail
    part, inner = splitpart(head)
    return part, isnothing(part) ? x : Expr(:., inner, tail)
end

# Return `NAME` of `TypeName.NAME`.
function qualifiedname(x, source::LineNumberNode)
    isexpr(x, :., 2) && x.args[1] isa Symbol && x.args[2] isa QuoteNode && x.args[2].value isa Symbol || throw(syntax_error(source))
    return x.args[2].value
end

# Split `name[::Type][ = default]`.
function split_declaration(ex)
    default = nothing
    if isexpr(ex, :(=), 2)
        ex, default = ex.args[1], Some(ex.args[2])
    end
    type = nothing
    if isexpr(ex, :(::), 2)
        ex, type = ex.args
    end
    return ex, type, default
end

# Return the text of the type (`istype`) or default `ex` of the override `o` as written in its `@override` statement, in parentheses if the field line needs them, or `nothing` if the file is unreadable or the text spans several lines.
# An `Expr` keeps no spelling: `0.0m/s` and `(0.0m)/s` parse to the same `Expr`, which `print` writes as `(0.0m) / s`.
# No printing rule can restore it: `2pi/3` and `2 * pi / 3` parse to the same `Expr` as well, so any rule changes one of them.
# JuliaSyntax keeps the source range of each syntax node, so the text is that of the type or default node of `o` parsing to `ex`.
function spelling(ex::Expr, o::Override, istype::Bool)
    file = string(o.source.file)
    isfile(file) || return nothing
    statement = ""
    for line in Iterators.drop(eachline(file), o.source.line - 1)
        statement *= line * '\n'
        isexpr(Meta.parse(statement; raise = false), :incomplete) || break
    end
    target = striplines(ex)
    for node in overrideparts(JuliaSyntax.parsestmt(JuliaSyntax.SyntaxNode, statement; ignore_errors = true), o)
        striplines(Expr(node)) == target || continue
        text = String(JuliaSyntax.sourcetext(node))
        occursin('\n', text) && return nothing
        # The source range of a parenthesized node excludes the parentheses, which the field line may need, like for `(a ? B : C)` or a macro call as a type.
        line(t) = striplines(Meta.parse(istype ? "_::$t = _" : "_::_ = $t"; raise = false))
        return line(text) == line("($text)") ? text : "($text)"
    end
    return nothing
end

# The syntax nodes of the type and default of the `@override` statement of `o` in `node`, recursively.
function overrideparts(node, o::Override, parts = JuliaSyntax.SyntaxNode[])
    children = something(JuliaSyntax.children(node), ())
    if JuliaSyntax.kind(node) == JuliaSyntax.K"macrocall" && Expr(node).args[1] === Symbol("@override")
        # Several overrides on one line need the one of `o`, which is the only one for its ROS names in its part.
        parsed = Override(Expr(node))
        (parsed.rosnames, parsed.part) == (o.rosnames, o.part) && foreach(arg -> declarationparts!(parts, arg), children[2:end])
    else
        foreach(child -> overrideparts(child, o, parts), children)
    end
    return parts
end

# Collect the type and default of the declaration `node`, `name[::Type][ = default]`.
function declarationparts!(parts, node)
    kind = JuliaSyntax.kind(node)
    if kind == JuliaSyntax.K"="
        name, default = JuliaSyntax.children(node)
        push!(parts, default)
        declarationparts!(parts, name)
    elseif kind == JuliaSyntax.K"::"
        push!(parts, last(JuliaSyntax.children(node)))
    end
    return parts
end

# `ex` without source locations, which differ between a parsed text and the override, also in a macro call like `u"m"`.
function striplines(ex::Expr)
    args = Any[]
    for (i, a) in enumerate(ex.args)
        if a isa LineNumberNode
            # A macro call keeps its position for the source location.
            ex.head === :macrocall && i == 2 && push!(args, nothing)
        else
            push!(args, striplines(a))
        end
    end
    return Expr(ex.head, args...)
end
striplines(x) = x

rosfieldnames(x::Symbol, ::LineNumberNode) = [x]
function rosfieldnames(x, source::LineNumberNode)
    isexpr(x, :tuple) && length(x.args) >= 2 && all(a -> a isa Symbol, x.args) || throw(syntax_error(source))
    return Symbol[x.args...]
end

"""
    JuliaField(name, type, default, rosfields)

Describe a field of a generated Julia type: its name, type and default expression, and the range of ROS fields it covers.
"""
struct JuliaField
    name::Symbol
    type::Any
    default::Any
    rosfields::UnitRange{Int}
end

# The expression of the type `T` in a module that imports ROS types.
typeexpr(T) = parentmodule(T) === ROSMessages ? Expr(:., :ROSMessages, QuoteNode(nameof(T))) : nameof(T)

"""
    juliatype(T::Type, reference)

Return the expression of the Julia type of a field of type `T` (see [`parse_type`](@ref)), calling `reference(name::MsgName)` for the Julia type of a nested message.

It's important to use an `SVector` and not an `MVector` for fixed-size arrays even in mutable messages, as an `MVector` is a mutable struct, which Julia stores as a pointer instead of inline as C does.

```jldoctest
julia> ROSMessages.juliatype(ROSMessages.parse_type("float64[9]", ""), identity)
:(ROSMessages.SVector{9, Float64})

julia> ROSMessages.juliatype(ROSMessages.parse_type("Header[]", "std_msgs"), name -> Symbol(name.name))
:(ROSMessages.Sequence{Header})
```
"""
juliatype(T::Type, _) = typeexpr(T)
juliatype(T::Type{<:Nested}, reference) = reference(msgname(T))
juliatype(::Type{SVector{N, T}}, reference) where {N, T} = :(ROSMessages.SVector{$N, $(juliatype(T, reference))})
juliatype(::Type{Sequence{T}}, reference) where T = :(ROSMessages.Sequence{$(juliatype(T, reference))})

"""
    juliadefault(T::Type, default, reference)

Return the default expression of a field of type `T` with the parsed ROS default `default` (`nothing` if none), calling `reference` like [`juliatype`](@ref).

Strings and sequences start empty, because their memory may only be allocated by C, which the C `init` function of the message ([`init!`](@ref)) does when it applies their ROS defaults. Every value needs a default, as the C library reallocates a string or sequence based on its size and capacity.

```jldoctest
julia> ROSMessages.juliadefault(ROSMessages.parse_type("int16[2]", ""), Int16[3, -1], identity)
:(ROSMessages.SVector{2, Int16}(3, -1))

julia> ROSMessages.juliadefault(ROSMessages.parse_type("string", ""), "ignored", identity)
:(ROSMessages.ROSString())

julia> ROSMessages.juliadefault(ROSMessages.parse_type("Point[2]", "geometry_msgs"), nothing, name -> Symbol(name.name))
:(fill(Point(), ROSMessages.SVector{2, Point}))
```
"""
juliadefault(T::Type, _, reference) = :($(juliatype(T, reference))())
juliadefault(::Type{T}, default, _) where T <: Real = something(default, zero(T))
function juliadefault(::Type{SVector{N, T}}, default, reference) where {N, T}
    type = juliatype(SVector{N, T}, reference)
    T <: Real || return :(fill($(juliadefault(T, nothing, reference)), $type))
    return isnothing(default) ? :(zero($type)) : :($type($(default...)))
end

"""
    overridedefault(T::Type, value::Real)

Return the default of a field whose ROS type is numeric with the default `value`, if an override sets its type to `T` without a default.

A `Real` type gets `value` converted, so `@override service::UInt16` has the default `0x0000`. Another primitive type of the size of `value`, like an enum or bit flag type, gets the bits of `value`, and any other type is called without arguments.

```jldoctest
julia> @enum Level::Int8 low high

julia> ROSMessages.overridedefault(Int16, Int8(-2)), ROSMessages.overridedefault(Level, Int8(1))
(-2, high)
```
"""
overridedefault(::Type{T}, value::Real) where T <: Real = T(value)
overridedefault(::Type{T}, value::Real) where T = isprimitivetype(T) && sizeof(T) == sizeof(value) ? reinterpret(T, value) : T()

"""
    splitoverrides(def::Definition, overrides)

Return the overrides of fields of `def` by the name of their first ROS field, the pairs of overridden constants and their overrides, and the renames of constant groups, after checking that the overrides of fields and constants follow the order of `def`.

```jldoctest
julia> def = ROSMessages.parse_definition("int32 X = 1\\nfloat64 lat\\nfloat64 lon", ROSMessages.MsgName("p", "msg", "Fix"));

julia> overrides = ROSMessages.Override.([:(@override X as Y), :(@override (lat, lon) as position::Position)]);

julia> fieldoverrides, constants = ROSMessages.splitoverrides(def, overrides);

julia> collect(keys(fieldoverrides)), [(k.name, o.juliafield) for (k, o) in constants]
([:lat], [(:X, :Y)])

julia> ROSMessages.splitoverrides(def, reverse(overrides))
ERROR: ArgumentError: none:1: Overrides need to follow the order of p/msg/Fix, but `X` comes before the previous override.
[...]
```
"""
function splitoverrides(def::Definition, overrides::AbstractVector{Override})
    fieldoverrides = Dict{Symbol, Override}()
    constants = Tuple{Constant, Override}[]
    groups = Override[]
    previous = -1
    for o in overrides
        name = first(o.rosnames)
        isnothing(o.grouptype) || (push!(groups, o); continue)
        i = findfirst(f -> f.name === name, def.fields)
        c = findfirst(c -> c.name === name, def.constants)
        line = if isnothing(i)
            if isnothing(c)
                # Groups only exist after grouping, so `constantcode` checks the name, and a group rename may stand anywhere.
                length(o.rosnames) == 1 && o.target isa Symbol && isnothing(o.type) && isnothing(o.default) ||
                    throw(override_error(o.source, "`$name` is neither a field nor a constant of $(def.name), and a constant group can only be renamed with `@override $name as NEW_NAME`."))
                push!(groups, o)
                continue
            end
            def.constants[c].line
        else
            def.fields[i].line
        end
        line > previous || throw(override_error(o.source, "Overrides need to follow the order of $(def.file), but `$name` comes before the previous override."))
        if isnothing(c)
            o.target isa Expr && throw(override_error(o.source, "Only constants can be renamed to a qualified name, but `$name` is a field."))
            stop = i + length(o.rosnames) - 1
            stop <= length(def.fields) && [f.name for f in def.fields[i:stop]] == o.rosnames ||
                throw(override_error(o.source, "Fields overridden together need to be consecutive in $(def.file)."))
            length(o.rosnames) == 1 || !isnothing(o.type) ||
                throw(override_error(o.source, "Fields overridden together need a type."))
            fieldoverrides[name] = o
            line = def.fields[stop].line
        else
            length(o.rosnames) == 1 || throw(override_error(o.source, "Only fields can be overridden together, but `$name` is a constant."))
            isnothing(o.default) || throw(override_error(o.source, "The value of constant `$name` cannot be overridden."))
            push!(constants, (def.constants[c], o))
        end
        previous = line
    end
    return fieldoverrides, constants, groups
end
