using ROSMessages
using ROSMessages: MsgName, Override, parse_definition, parse_type, parse_value, splitoverrides, juliafields, read_definition, clayout, check_layout, importrosmsg
using Aqua
using Documenter
using StaticArrays
using Test
using Unitful

@testset "Aqua.jl" begin
    Aqua.test_all(ROSMessages)
end

const INSTALLED_PREFIXES = split(get(ENV, "AMENT_PREFIX_PATH", ""), ':'; keepempty = false)

# Test definitions take precedence over any installed ROS packages.
const PREFIX = mktempdir()
function definefile(path, text)
    mkpath(dirname(path))
    write(path, text)
end
definefile(joinpath(PREFIX, "share", "builtin_interfaces", "msg", "Time.msg"), "int32 sec\nuint32 nanosec\n")
definefile(joinpath(PREFIX, "share", "std_msgs", "msg", "Header.msg"), "builtin_interfaces/Time stamp\nstring frame_id\n")
definefile(joinpath(PREFIX, "share", "std_msgs", "msg", "Char.msg"), "uint8 data\n")
definefile(joinpath(PREFIX, "share", "std_msgs", "msg", "String.msg"), "string data\n")
definefile(joinpath(PREFIX, "share", "std_msgs", "msg", "ColorRGBA.msg"), "float32 r\nfloat32 g\nfloat32 b\nfloat32 a\n")
definefile(joinpath(PREFIX, "share", "geometry_msgs", "msg", "Vector3.msg"), "float64 x\nfloat64 y\nfloat64 z\n")
definefile(joinpath(PREFIX, "share", "sensor_msgs", "msg", "NavSatStatus.msg"), """
    int8 STATUS_UNKNOWN = -2
    int8 STATUS_NO_FIX = -1
    int8 STATUS_FIX = 0
    int8 STATUS_SBAS_FIX = 1
    int8 STATUS_GBAS_FIX = 2
    int8 status -2
    uint16 SERVICE_UNKNOWN = 0
    uint16 SERVICE_GPS = 1
    uint16 SERVICE_GLONASS = 2
    uint16 SERVICE_COMPASS = 4
    uint16 SERVICE_GALILEO = 8
    uint16 service
    """)
definefile(joinpath(PREFIX, "share", "sensor_msgs", "msg", "NavSatFix.msg"), """
    std_msgs/Header header
    NavSatStatus status
    float64 latitude
    float64 longitude
    float64 altitude
    float64[9] position_covariance
    uint8 COVARIANCE_TYPE_UNKNOWN = 0
    uint8 COVARIANCE_TYPE_APPROXIMATED = 1
    uint8 COVARIANCE_TYPE_DIAGONAL_KNOWN = 2
    uint8 COVARIANCE_TYPE_KNOWN = 3
    uint8 position_covariance_type
    """)
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Inner.msg"), "int16 value 5\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Blank.msg"), "# Only a comment\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Wide.msg"), "uint64 data\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Bytes.msg"), "uint8[8] data\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Tail.msg"), "uint32 x\nuint8 y\nuint8 z\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "StringPair.msg"), "string[2] pair\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Labeled.msg"), "string label\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Labels.msg"), "Labeled[] all\nLabeled one\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Both.msg"), "uint16 STATUS=7\nuint8 STATUS_A=0\nuint8 STATUS_B=1\nuint8 status\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "srv", "Modes.srv"), "uint8 MODE_A=0\nuint8 MODE_B=1\nuint8 mode\n---\nuint8 MODE_X=0\nuint8 MODE_Y=1\nuint8 mode\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Temps.msg"), "uint8 T_LOW=0\nuint8 T_HIGH=1\nuint8 t\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "srv", "Twice.srv"),
    "uint8 MODE_A=0\nuint8 MODE_B=1\nuint8 first\nuint8 MODE_C=0\nuint8 MODE_D=1\nuint8 second\n---\nuint8 MODE_X=0\nuint8 MODE_Y=1\nuint8 mode\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "TwoModes.msg"), "uint8 MODE_A=0\nuint8 MODE_B=1\nuint8 first\nuint8 MODE_T=0\nuint8 MODE_U=1\nuint8 second\n")
definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Mixed.msg"), """
    # A comment line
    uint8 KIND_A = 1
    string GREETING='hello'
    uint8 kind
    uint64 big 7
    float64[3] xyz [1.0, 2.0, 3.0]
    string<=5 name "abc"
    string[] names
    bool[2] flags [true, false]
    Inner inner
    Inner[2] inners
    Inner[<=3] more
    """)
definefile(joinpath(PREFIX, "share", "rosmessages_test", "srv", "Echo.srv"), "string text\n---\nstring text\nbool ok\n")
definefile(joinpath(PREFIX, "share", "example_interfaces", "srv", "AddTwoInts.srv"), "int64 a\nint64 b\n---\nint64 sum\n")
definefile(joinpath(PREFIX, "share", "example_interfaces", "srv", "Trigger.srv"), "---\nbool success\nstring message\n")
ENV["AMENT_PREFIX_PATH"] = join([PREFIX; INSTALLED_PREFIXES], ':')

newmodule() = (m = Module(); Core.eval(m, :(using ROSMessages, StaticArrays, Unitful)); m)
const NOCONSTANTS = Tuple{ROSMessages.Constant, Override}[]
evalimport(m::Module, ex) = Core.eval(m, macroexpand(m, ex))
expansionerror(m::Module, ex) = try
    macroexpand(m, ex)
    nothing
catch e
    e isa ArgumentError || rethrow()
    e
end
# Since Julia 1.12, code sees the definitions evaluated after it started only in a new world.
macro latest()
    return isdefined(Core, Symbol("@latestworld")) ? esc(:(Core.@latestworld)) : nothing
end

@importrosmsg immutable std_msgs/Header
@importrosmsg sensor_msgs/NavSatFix

@testset "ROSString" begin
    let abc = "abc"
        @test abc |> ROSString |> string == "ROSString(\"abc\")"
    end
    # Two-arg `show` of a null `ROSString` must be round-trippable.
    @test string(ROSString()) == "ROSString()"

    # Round-trippability: parsing the 2-arg `show` must yield an object whose 2-arg `show` is identical.
    for s in ("", "abc", "hello \"world\"", "back\\slash", "newline\nhere", "tab\there")
        @test (r = s |> ROSString |> repr) |> Meta.parse |> eval |> repr == r
    end
    @test (r = ROSString() |> repr) |> Meta.parse |> eval |> repr == r

    units = transcode(UInt16, "Grüße")
    GC.@preserve units begin
        wide = ROSU16String(pointer(units), length(units), length(units))
        @test unsafe_string(wide) == "Grüße" && repr(wide) == "ROSU16String(\"Grüße\")"
        @test wide == ROSU16String(pointer(units), length(units), length(units)) && wide != ROSU16String()
    end
    @test unsafe_string(ROSU16String()) == "" && repr(ROSU16String()) == "ROSU16String()"
end

@testset "Equality and hash compare contents" begin
    # Equal strings at different addresses.
    a, b = "frame", String(collect("frame"))
    GC.@preserve a b begin
        @test ROSString(a) == ROSString(b)
        @test hash(ROSString(a)) == hash(ROSString(b))
        @test ROSString(a) != ROSString("other")
        # `Header` is immutable, so its fallback `===` would compare the pointers.
        x, y = Header(frame_id = ROSString(a)), Header(frame_id = ROSString(b))
        @test x == y
        @test isequal(x, y)
        @test hash(x) == hash(y)
    end
    @test ROSString() == ROSString("")
    @test NavSatFix(latitude = -0.0) == NavSatFix(latitude = 0.0)
    @test !isequal(NavSatFix(latitude = -0.0), NavSatFix(latitude = 0.0))
end

@testset "Override syntax" begin
    o(ex) = (parsed = Override(ex); (parsed.rosnames, parsed.juliafield, parsed.type, parsed.default))
    @test :(@override ros_field) |> o == ([:ros_field], :ros_field, nothing, nothing)
    @test :(@override ros_field = 1+0) |> o == ([:ros_field], :ros_field, nothing, Some(:(1+0)))
    @test :(@override ros_field = nothing) |> o == ([:ros_field], :ros_field, nothing, Some(:nothing))
    @test :(@override ros_field::JuliaType) |> o == ([:ros_field], :ros_field, :JuliaType, nothing)
    @test :(@override ros_field::JuliaType = a) |> o == ([:ros_field], :ros_field, :JuliaType, Some(:a))
    @test :(@override ros_field as julia_field) |> o == ([:ros_field], :julia_field, nothing, nothing)
    @test :(@override ros_field as julia_field = a) |> o == ([:ros_field], :julia_field, nothing, Some(:a))
    @test :(@override ros_field as julia_field::JuliaType) |> o == ([:ros_field], :julia_field, :JuliaType, nothing)
    @test :(@override ros_field as julia_field::JuliaType = a) |> o == ([:ros_field], :julia_field, :JuliaType, Some(:a))
    @test :(@override (a, b)::JuliaType) |> o == ([:a, :b], :a, :JuliaType, nothing)
    @test :(@override (a, b) as c::JuliaType = d) |> o == ([:a, :b], :c, :JuliaType, Some(:d))
    @test :(@override CONSTANT as ALIAS::Flag) |> o == ([:CONSTANT], :ALIAS, :Flag, nothing)
    @test :(@override CONSTANT as Msg.ALIAS::Flag) |> o == ([:CONSTANT], :ALIAS, :Flag, nothing)
    # The target tells a module constant (a name) from a renamed property (a qualified name) and from no rename (`nothing`).
    @test [Override(ex).target for ex in (:(@override C), :(@override C as D), :(@override C as Msg.D::T))] == [nothing, :D, :(Msg.D)]
    @test Override(:(@override G.T as H)).grouptype === :T && Override(:(@override G as H)).grouptype === nothing
    # A service override names its part first, for every form.
    for (ex, part, rosnames) in ((:(@override Request.a::T), :Request, [:a]), (:(@override Response.(a, b) as c::T), :Response, [:a, :b]),
                                 (:(@override Request.G.T as H), :Request, [:G]), (:(@override a), nothing, [:a]))
        @test (Override(ex).part, Override(ex).rosnames) == (part, rosnames)
    end
    for invalid in (:(@override a b), :(@override (a,) as b), :(@override a as b.c.d), :(@override a as (b, c)), :(@override f(a)), :(@other a), :(a = 1),
                    :(@override G.T as H::X), :(@override G.T as M.H))
        @test_throws ArgumentError Override(invalid)
    end
    @test_throws ArgumentError macroexpand(@__MODULE__, :(@override a))
end

@testset "Definition parsing" begin
    name = MsgName("p", "msg", "M")
    d = parse_definition("int8 A=-1\nint8 B = 2 # spaces around `=`\n\tuint8 tabbed\nint8 x\nint8 y 3", name)
    @test [(c.name, c.value) for c in d.constants] == [(:A, Int8(-1)), (:B, Int8(2))]
    @test typeof(d.constants[1].value) == Int8
    @test [(f.name, f.default) for f in d.fields] == [(:tabbed, nothing), (:x, nothing), (:y, 3)]
    # Like the reference parser, a `=` makes a line a constant even in a string default, and a `#` starts a comment even in a string.
    @test_throws ArgumentError parse_definition("string s \"a = b\"", name)
    @test parse_definition("string t 'with # hash'", name).fields[1].default == "'with"

    @test parse_value(parse_type("bool", ""), "FALSE") === false
    @test parse_value(parse_type("uint16", ""), "0x10") === 0x0010
    @test parse_value(parse_type("float32", ""), "1e3") === 1f3
    @test parse_value(parse_type("string<=3", ""), "\"abc\"") == "abc"
    @test parse_value(parse_type("wstring", ""), "'\\'q\\''") == "'q'"
    @test parse_value(parse_type("string[2]", ""), "[\"a,b\", c]") == ["a,b", "c"]
    @test parse_value(parse_type("int8[]", ""), "[]") == Int8[]
    @test parse_value(parse_type("int8[<=2]", ""), "[1,2]") == Int8[1, 2]
    for (type, value) in (("bool", "yes"), ("int8", "128"), ("uint8", "-1"), ("float64", "pi"),
                          ("int8[2]", "[1]"), ("int8[2]", "1, 2"), ("string", "\"a\"b\""), ("Header", "x"))
        @test_throws ArgumentError parse_value(parse_type(type, ""), value)
    end

    @test parse_type("time", "p") == ROSMessages.Nested{:builtin_interfaces, :Time}
    @test parse_type("duration", "p") == ROSMessages.Nested{:builtin_interfaces, :Duration}
    @test parse_type("other_pkg/Thing[4]", "p") == SVector{4, ROSMessages.Nested{:other_pkg, :Thing}}
    @test parse_type("string<=3[<=2]", "p") == ROSMessages.Sequence{ROSString}
    for type in ("int8[0]", "int8[x]", "int8[<=]", "string<=0", "int8<=2", "a/b/C", "bad__pkg/Thing", "p/lowercase", "Under_score")
        @test_throws ArgumentError parse_type(type, "p")
    end

    for line in ("int8", "int8 Bad", "int8 bad_", "int8 bad__name", "int8 _x", "int8 lower = 1", "int8 X_ = 1", "Inner X = 1", "int8[2] X = [1, 2]", "Inner x 1")
        err = try
            parse_definition("int8 ok\n$line", name)
            nothing
        catch e
            e isa ArgumentError || rethrow()
            e
        end
        @test err isa ArgumentError
        @test startswith(err.msg, "p/msg/M:2: ")
    end

    @test only(parse_definition("# no fields\nint8 C = 1", name).fields).name === :structure_needs_at_least_one_member
    response = read_definition(MsgName("rosmessages_test", "srv", "Echo_Response"))
    @test [f.name for f in response.fields] == [:text, :ok]
    @test response.fields[2].line == 4
    @test_throws ArgumentError read_definition(MsgName("rosmessages_test", "msg", "Missing"))
end

@testset "Override application" begin
    def = parse_definition("int32 X = 1\nfloat64 latitude\nfloat64 longitude\nuint8 status\nint32 Y = 2", MsgName("p", "msg", "Fix"))
    function apply(lines...)
        fieldoverrides, constants = splitoverrides(def, Override[Override(l) for l in lines])
        return juliafields(def, fieldoverrides, identity, Dict{Int, ROSMessages.ConstantGroup}()), constants
    end
    fields, constants = apply(:(@override X as Z::Flag), :(@override (latitude, longitude) as position::Position = Position(0, 0)), :(@override status = 3))
    @test [(f.name, f.type, f.default, f.rosfields) for f in fields] == [(:position, :Position, :(Position(0, 0)), 1:2), (:status, :UInt8, 3, 3:3)]
    @test [(c.name, o.juliafield, o.type) for (c, o) in constants] == [(:X, :Z, :Flag)]
    @test apply(:(@override status::Status))[1][3].default == :(ROSMessages.overridedefault(Status, UInt8(0x00)))
    @test apply(:(@override (latitude, longitude) as position::Position))[1][1].default == :(Position())
    for invalid in ((:(@override latitude), :(@override X)),                      # order
                    (:(@override longitude), :(@override longitude)),             # duplicate
                    (:(@override missing),),                                      # unknown
                    (:(@override (latitude, status)::T),),                        # not consecutive
                    (:(@override (latitude, longitude)),),                        # no type
                    (:(@override (status, Y)::T),),                               # beyond the fields
                    (:(@override X = 3),),                                        # constant value
                    (:(@override (X, latitude)::T),),                             # constant in a group
                    (:(@override status as Fix.state),))                          # qualified field
        @test_throws ArgumentError apply(invalid...)
    end
end

@testset "Parametric reconstructors" begin
    m = newmodule()
    Core.eval(m, :(@kwdef! mutable struct Parametric{T <: Integer, U <: AbstractFloat}
        value::T = zero(T)
        scale::U = one(U)
        required::Int
    end))
    Core.eval(m, :(@kwdef! struct Immutable{T}
        value::T = zero(T)
    end))
    @latest
    x = m.Parametric{Int32, Float64}(value = 7, scale = 2, required = 3)
    @test m.Parametric!(x; required = 4) === x
    @test (x.value, x.scale, x.required) === (Int32(0), 1.0, 4)
    @test m.Parametric!(x; value = 5, scale = 3, required = 6) === x
    @test (x.value, x.scale, x.required) === (Int32(5), 3.0, 6)
    @test_throws UndefKeywordError m.Parametric!(x)
    @test !isdefined(m, :Immutable!)
    evalimport(m, :(@importrosmsg rosmessages_test/Inner as GenericInner{T}))
    @latest
    inner = m.GenericInner{Int32}(value = 7)
    @test m.GenericInner!(inner) === inner && inner.value == 5
    @test m.GenericInner!(inner; value = 9) === inner && inner.value == 9
end

@testset "Imports" begin
    m = newmodule()
    evalimport(m, :(@importrosmsg immutable rosmessages_test/Mixed))
    @latest
    x = m.Mixed()
    @test (x.kind, x.big, x.xyz, x.flags) == (0x00, UInt64(7), SVector(1.0, 2.0, 3.0), SVector(true, false))
    @test x.inner == m.Inner(5) && x.inners == fill(m.Inner(5), SVector{2, m.Inner}) && isempty(x.more)
    # Strings and sequences start empty, as only C may allocate their memory.
    @test x.name == ROSString() && x.names isa Sequence{ROSString} && isempty(x.names)
    @test m.Mixed.KIND_A === 0x01 && m.Mixed.GREETING == "hello"
    @test !ismutabletype(m.Mixed) && ROSMessages.rosname(m.Mixed) == "rosmessages_test/msg/Mixed"
    @test x == m.Mixed() && isequal(x, m.Mixed()) && hash(x) == hash(m.Mixed())
    @test x != m.Mixed(kind = 1)
    # A second import of the same type in the same mutability is a no-op, another mutability is an error.
    @test evalimport(m, :(@importrosmsg immutable rosmessages_test/Mixed)) === nothing
    @test expansionerror(m, :(@importrosmsg rosmessages_test/Mixed)) isa ArgumentError
    @test importrosmsg(m, "rosmessages_test", "msg", "Mixed"; mutable = false) === :Mixed

    # Explicit imports are mutable by default, nested types are always immutable.
    evalimport(m, :(@importrosmsg rosmessages_test/Mixed as MutableMixed))
    @latest
    y = m.MutableMixed()
    @test ismutabletype(m.MutableMixed) && fieldtype(m.MutableMixed, :inner) === m.Inner && !ismutabletype(m.Inner)
    @test m.MutableMixed!(y; kind = 2) === y && y.kind == 2
    @test copy!(m.MutableMixed(), y) == y
    copied = m.MutableMixed()
    copy!(copied, y)
    @test @allocated(copy!(copied, y)) == 0
    # Without a Julia name, `importrosmsg` finds the type by its ROS name and mutability.
    @test importrosmsg(m, "rosmessages_test", "msg", "Mixed") === :MutableMixed

    evalimport(m, :(@importrosmsg rosmessages_test/Blank))
    @test importrosmsg(m, "rosmessages_test", "srv", "Echo") == (:Echo_Request, :Echo_Response)
    @latest
    @test fieldnames(m.Blank) == (:structure_needs_at_least_one_member,) && ismutabletype(m.Blank)
    @test fieldnames(m.Echo_Response) == (:text, :ok) && ismutabletype(m.Echo_Request)
    # Importing an existing service again needs no installed definition.
    withenv("AMENT_PREFIX_PATH" => "") do
        @test evalimport(m, :(@importrosmsg rosmessages_test/srv/Echo)) === nothing
    end
    # A service override starts with the part it overrides, and only a service override does.
    @test contains(expansionerror(m, :(@importrosmsg rosmessages_test/srv/Echo as E begin
        @override text
    end)).msg, "needs to start with `Request.` or `Response.`")
    evalimport(m, :(@importrosmsg rosmessages_test/srv/Echo as Renamed begin
        @override Request.text as query
        @override Response.ok as success
    end))
    @latest
    @test fieldnames(m.Renamed_Request) == (:query,) && fieldnames(m.Renamed_Response) == (:text, :success)
    @test contains(expansionerror(m, :(@importrosmsg rosmessages_test/Mixed as Qualified begin
        @override Request.kind
    end)).msg, "but rosmessages_test/msg/Mixed is a message")

    # Nested types are found by their ROS name, also under another Julia name.
    m = newmodule()
    evalimport(m, :(@importrosmsg immutable rosmessages_test/Inner as Renamed))
    evalimport(m, :(@importrosmsg rosmessages_test/Mixed))
    @latest
    @test fieldtype(m.Mixed, :inner) === m.Renamed && !isdefined(m, :Inner)

    # A mutable import cannot be nested, as Julia would store it as a pointer.
    m = newmodule()
    evalimport(m, :(@importrosmsg rosmessages_test/Inner))
    @latest
    err = expansionerror(m, :(@importrosmsg rosmessages_test/Mixed))
    @test err isa ArgumentError && contains(err.msg, "@importrosmsg immutable rosmessages_test/msg/Inner as OtherName")
    evalimport(m, :(@importrosmsg immutable rosmessages_test/Inner as InlineInner))
    evalimport(m, :(@importrosmsg rosmessages_test/Mixed))
    @latest
    @test fieldtype(m.Mixed, :inner) === m.InlineInner

    # A name that is taken by something else is no reason to silently reuse it.
    m = newmodule()
    Core.eval(m, :(struct Inner; value::Int16; end))
    @latest
    @test expansionerror(m, :(@importrosmsg rosmessages_test/Mixed)) isa ArgumentError
    @test expansionerror(m, :(@importrosmsg rosmessages_test/Inner)) isa ArgumentError
    @test expansionerror(newmodule(), :(@importrosmsg std_msgs/Char)) isa ArgumentError
    evalimport(m, :(@importrosmsg std_msgs/Char as ROSChar))
    @latest
    @test sizeof(m.ROSChar) == 1

    for invalid in (:(@importrosmsg), :(@importrosmsg Header), :(@importrosmsg lazy std_msgs/Header), :(@importrosmsg std_msgs/action/Header),
                    :(@importrosmsg std_msgs/Header as), :(@importrosmsg std_msgs/Header as Stamped extra), :(@importrosmsg std_msgs/Header in file),
                    :(@importrosmsg std_msgs/Header in include("Header.jl")), :(@importrosmsg std_msgs/Header in "a.jl" as B in "b.jl"),
                    :(@importrosmsg Std_msgs/Header), :(@importrosmsg std_msgs/header))
        @test expansionerror(newmodule(), invalid) isa ArgumentError
    end
end

@testset "Overrides" begin
    m = newmodule()
    evalimport(m, :(@importrosmsg immutable builtin_interfaces/Time as ROSTime begin
        @override sec::typeof(Int32(0)u"s") = 0u"s"
        @override nanosec::typeof(UInt32(0)u"ns") = 0u"ns"
    end))
    @latest
    @test m.ROSTime().sec === Int32(0)u"s"
    evalimport(m, :(@importrosmsg immutable std_msgs/Header begin
        @override stamp::ROSTime
        @override frame_id as frame
    end))
    @latest
    @test fieldnames(m.Header) == (:stamp, :frame) && m.Header().stamp == m.ROSTime()
    evalimport(m, :(@importrosmsg sensor_msgs/NavSatFix begin
        @override (latitude, longitude) as coordinates::NTuple{2, typeof(1.0u"°")} = (NaN * u"°", NaN * u"°")
        @override altitude::typeof(1.0u"m") = NaN * u"m"
        @override position_covariance::SMatrix{3, 3, typeof(1.0u"m^2"), 9} = zeros(SMatrix{3, 3, typeof(1.0u"m^2")})
        @override COVARIANCE_TYPE_KNOWN as KNOWN
    end))
    status_module = newmodule()
    evalimport(status_module, :(@importrosmsg immutable sensor_msgs/NavSatStatus as Status begin
        @override STATUS_NO_FIX
        @override STATUS_FIX as FIX::Int16
        @override STATUS_SBAS_FIX as Status.SBAS_FIX
        @override STATUS_GBAS_FIX::Int16
        @override SERVICE_GPS as Status.GPS::UInt32
    end))
    @latest
    @test fieldtype(m.NavSatFix, :header) === m.Header && sizeof(m.NavSatFix) == 144
    @test isnan(m.NavSatFix().altitude) && m.KNOWN === 0x03
    @test UInt8(m.COVARIANCE_TYPE.KNOWN) === 0x03
    @test_throws (VERSION >= v"1.12" ? FieldError : ErrorException) m.NavSatFix.COVARIANCE_TYPE_KNOWN
    # An unqualified name defines a module constant, a qualified one renames the property. Converting `STATUS_GBAS_FIX` ends the block of the other `STATUS` constants, which share no prefix after the renaming, so `status`, the only `int8` field, names their group.
    @test status_module.FIX === Int16(0) && Int8(status_module.STATUS.STATUS_FIX) === Int8(0)
    @test Int8(status_module.STATUS.SBAS_FIX) === Int8(1) && status_module.Status.GPS === UInt32(1) && status_module.Status.STATUS_GBAS_FIX === Int16(2)
    @test !isdefined(status_module, :SBAS_FIX) && !isdefined(status_module, :STATUS_NO_FIX) && fieldtype(status_module.Status, :status) === status_module.STATUS.T
    @test UInt16(status_module.SERVICE.GLONASS) == 0x0002 && status_module.Status.SERVICE_UNKNOWN === 0x0000
    @test_throws (VERSION >= v"1.12" ? FieldError : ErrorException) status_module.Status.STATUS_SBAS_FIX
    for invalid in (:(@override STATUS_FIX as NavSatStatus.FIX),        # not the Julia name of the imported type
                    :(@override STATUS_FIX as Status2.STATUS_SBAS_FIX))  # duplicate property
        @test_throws ArgumentError evalimport(status_module, :(@importrosmsg immutable sensor_msgs/NavSatStatus as Status2 begin
            $invalid
        end))
    end

    # Overrides that change the memory layout.
    m = newmodule()
    Core.eval(m, :(mutable struct Boxed; value::Int16; end))
    @latest
    for (i, override) in enumerate((:(@override big::NTuple{8, UInt8}),   # same size, but no 8-byte alignment
                                    :(@override big::UInt32),
                                    :(@override inner::Boxed),            # mutable, so stored as a pointer
                                    :(@override inner::Integer),          # abstract, so stored as a pointer
                                    :(@override (kind, big)::Tuple{UInt8, UInt32})))
        @test_throws ArgumentError evalimport(m, :(@importrosmsg rosmessages_test/Mixed as $(Symbol(:Changed, i)) begin
            $override
        end))
    end
    # An override also needs to keep the layout of the elements of each sequence or string, also in arrays and nested messages.
    Core.eval(m, :(struct WideLabeled; label::ROSU16String; end))
    evalimport(m, :(@importrosmsg rosmessages_test/Inner as MutableInner))
    widestring = "elements of type UInt16 of 2 bytes instead of 1 bytes"
    for (i, (ros, override, message)) in enumerate(((:Mixed, :(@override more::Sequence{Int32}), "elements of type Int32 of 4 bytes instead of 2 bytes"),
                                                    (:Mixed, :(@override more::Sequence{NTuple{2, UInt8}}), "alignment 1 instead of 2 bytes"),
                                                    (:Mixed, :(@override more::Sequence{Boxed}), "Boxed, which is not an isbits type."),
                                                    (:Mixed, :(@override more::Sequence{MutableInner}), "not an isbits type. Import the ROS type"),
                                                    (:Mixed, :(@override names::Sequence{UInt8}), "elements of type UInt8 of 1 bytes instead of 24 bytes"),
                                                    (:Mixed, :(@override name::ROSU16String), widestring),
                                                    (:Mixed, :(@override names::Sequence{ROSU16String}), widestring),
                                                    (:Mixed, :(@override xyz::Sequence{Float64}), "neither a sequence nor a string"),
                                                    (:StringPair, :(@override pair::SVector{2, ROSU16String}), widestring),
                                                    (:Labels, :(@override all::Sequence{WideLabeled}), widestring),
                                                    (:Labels, :(@override one::WideLabeled), widestring)))
        err = try
            evalimport(m, :(@importrosmsg rosmessages_test/$ros as $(Symbol(:Elements, i)) begin
                $override
            end))
            nothing
        catch e
            e isa ArgumentError || rethrow()
            e
        end
        @test err isa ArgumentError && contains(err.msg, message)
    end
    # The reimport hint only fits a mutable ROS type.
    @test_throws r"Boxed, which is not an isbits type\.$" evalimport(m, :(@importrosmsg rosmessages_test/Mixed as BoxedOnly begin
        @override more::Sequence{Boxed}
    end))
    evalimport(m, :(@importrosmsg rosmessages_test/Labels))
    @latest
    @test fieldtype(m.Labels, :all) === Sequence{m.Labeled}
    # A rejected type is no import that a later one reuses, while its groups are.
    rejected = newmodule()
    @test_throws ArgumentError evalimport(rejected, :(@importrosmsg sensor_msgs/NavSatStatus begin
        @override status::Int16
    end))
    @test isnothing(ROSMessages.imported(rejected, MsgName("sensor_msgs", "msg", "NavSatStatus"), true))
    evalimport(rejected, :(@importrosmsg sensor_msgs/NavSatStatus as RetriedStatus))
    @latest
    @test fieldtype(rejected.RetriedStatus, :status) === rejected.STATUS.T
    evalimport(m, :(@importrosmsg rosmessages_test/Mixed as SameElements begin
        @override name::Sequence{UInt8}
        @override more::Sequence{Int16}
    end))
    @latest
    @test fieldtype(m.SameElements, :more) === Sequence{Int16} && fieldtype(m.SameElements, :name) === Sequence{UInt8}
    for (name, override) in ((:Wide, :(@override data::NTuple{8, UInt8})),
                             (:Bytes, :(@override data::UInt64)))
        for mutability in (:mutable, :immutable)
            err = try
                evalimport(newmodule(), :(@importrosmsg $mutability $(Expr(:call, :/, :rosmessages_test, name)) begin
                    $override
                end))
                nothing
            catch e
                e isa ArgumentError || rethrow()
                e
            end
            @test err isa ArgumentError && contains(err.msg, "alignment")
        end
    end
    for nested in (false, true)
        m = newmodule()
        Core.eval(m, :(struct Reference; value::String; end))
        Core.eval(m, nested ?
            :(struct Managed; value::Reference; size::UInt; capacity::UInt; end) :
            :(struct Managed; value::String; size::UInt; capacity::UInt; end))
        @latest
        @test Base.allocatedinline(m.Managed) && !isbitstype(m.Managed)
        err = try
            evalimport(m, :(@importrosmsg immutable std_msgs/Header begin
                @override frame_id as renamed::Managed
            end))
            nothing
        catch e
            e isa ArgumentError || rethrow()
            e
        end
        @test err isa ArgumentError && contains(err.msg, "isbits") && contains(err.msg, "frame_id")
    end
    for fieldtype in (:Integer, :(Union{Int8, UInt8}))
        err = try
            evalimport(newmodule(), :(@importrosmsg immutable rosmessages_test/Wide begin
                @override data::$fieldtype
            end))
            nothing
        catch e
            e isa ArgumentError || rethrow()
            e
        end
        @test err isa ArgumentError && contains(err.msg, "isbits") && contains(err.msg, "data")
    end
    m = newmodule()
    evalimport(m, :(@importrosmsg immutable rosmessages_test/Tail))
    evalimport(m, :(@importrosmsg immutable rosmessages_test/Tail as GroupedTail begin
        @override (y, z) as pair::NTuple{2, UInt8}
    end))
    @latest
    @test sizeof(m.Tail) == sizeof(m.GroupedTail) == 8

end

@testset "Constant enums" begin
    m = newmodule()
    evalimport(m, :(@importrosmsg immutable sensor_msgs/NavSatStatus as Status))
    @latest
    @test Int8(m.STATUS.UNKNOWN) == -2
    @test Int8(m.STATUS.NO_FIX) == -1
    @test UInt16(m.SERVICE.GPS) == 1
    @test_throws (VERSION >= v"1.12" ? FieldError : ErrorException) m.Status.STATUS_FIX

    evalimport(m, :(@importrosmsg sensor_msgs/NavSatStatus as MutableStatus))
    @latest
    @test Int8(m.STATUS.GBAS_FIX) == 2 && Int8(m.STATUS.NO_FIX) == -1

    collision = newmodule()
    Core.eval(collision, :(const STATUS = :already_defined))
    @test contains(expansionerror(collision, :(@importrosmsg sensor_msgs/NavSatStatus)).msg, "`@override STATUS as NEW_NAME`")
    @test_throws ArgumentError evalimport(newmodule(), :(@importrosmsg sensor_msgs/NavSatStatus as STATUS))
    # A renamed group types its field like before, and an unknown group name throws.
    evalimport(collision, :(@importrosmsg sensor_msgs/NavSatStatus begin
        @override STATUS as FIX_STATUS
    end))
    @latest
    @test fieldtype(collision.NavSatStatus, :status) === collision.FIX_STATUS.T && Int8(collision.FIX_STATUS.NO_FIX) == -1
    @test contains(expansionerror(newmodule(), :(@importrosmsg sensor_msgs/NavSatStatus begin
        @override STATE as OTHER
    end)).msg, "`STATE` is neither a field, a constant nor a constant group")
    # The new name cannot be a member, but the type of the group avoids the name of the group.
    @test contains(expansionerror(newmodule(), :(@importrosmsg sensor_msgs/NavSatStatus begin
        @override STATUS as FIX
    end)).msg, "cannot be named `FIX`")
    @test contains(expansionerror(newmodule(), :(@importrosmsg sensor_msgs/NavSatStatus begin
        @override STATUS as FIRST_STATUS
        @override STATUS as SECOND_STATUS
    end)).msg, "already renamed by an earlier override")
    # Two constants cannot define the same module constant.
    @test contains(expansionerror(newmodule(), :(@importrosmsg sensor_msgs/NavSatStatus begin
        @override STATUS_FIX as FIX
        @override STATUS_SBAS_FIX as FIX
    end)).msg, "`FIX` is already defined by this import")
    taken = newmodule()
    Core.eval(taken, :(const TAKEN = 1))
    @test contains(expansionerror(taken, :(@importrosmsg sensor_msgs/NavSatStatus begin
        @override STATUS_FIX as TAKEN
    end)).msg, "`TAKEN` already refers to 1")
    named_t = newmodule()
    evalimport(named_t, :(@importrosmsg sensor_msgs/NavSatStatus begin
        @override STATUS as T
    end))
    temps = newmodule()
    evalimport(temps, :(@importrosmsg rosmessages_test/Temps))
    @latest
    @test fieldtype(named_t.NavSatStatus, :status) === named_t.T.T_ && fieldtype(temps.Temps, :t) === temps.T.T_
    # A type name in the rename selects among groups of the same name.
    two_modes = newmodule()
    evalimport(two_modes, :(@importrosmsg rosmessages_test/TwoModes begin
        @override MODE.T_ as SECOND_MODE
    end))
    @latest
    @test fieldtype(two_modes.TwoModes, :first) === two_modes.MODE.T && fieldtype(two_modes.TwoModes, :second) === two_modes.SECOND_MODE.T_
    @test contains(expansionerror(newmodule(), :(@importrosmsg rosmessages_test/TwoModes begin
        @override MODE.X as OTHER
    end)).msg, "only `MODE.T` and `MODE.T_`")
    # With a constant of the same name, the type of the group targets it.
    both = newmodule()
    Core.eval(both, :(const STATUS = :already_defined))
    @test contains(expansionerror(both, :(@importrosmsg rosmessages_test/Both)).msg, "`@override STATUS.T as NEW_NAME`")
    evalimport(both, :(@importrosmsg rosmessages_test/Both begin
        @override STATUS.T as BOTH_STATUS
    end))
    @latest
    @test fieldtype(both.Both, :status) === both.BOTH_STATUS.T && both.Both.STATUS === 0x0007
    # A group of a nested message is renamed by importing that message first.
    @test contains(expansionerror(both, :(@importrosmsg sensor_msgs/NavSatFix)).msg, "sensor_msgs/msg/NavSatStatus is nested in the imported type")
    # Groups of the same name in both parts of a service get the name of their part, unless an override renames them.
    modes = newmodule()
    evalimport(modes, :(@importrosmsg rosmessages_test/srv/Modes))
    @latest
    @test fieldtype(modes.Modes_Request, :mode) === modes.MODE_REQUEST.T && fieldtype(modes.Modes_Response, :mode) === modes.MODE_RESPONSE.T
    taken = newmodule()
    Core.eval(taken, :(const MODE_REQUEST = 1))
    @test contains(expansionerror(taken, :(@importrosmsg rosmessages_test/srv/Modes)).msg, "`@override Request.MODE as NEW_NAME`")
    modes = newmodule()
    evalimport(modes, :(@importrosmsg rosmessages_test/srv/Modes begin
        @override Request.MODE as REQUEST_MODE
    end))
    @latest
    @test fieldtype(modes.Modes_Request, :mode) === modes.REQUEST_MODE.T && fieldtype(modes.Modes_Response, :mode) === modes.MODE.T
    # A rename takes one of two groups of the same name in a part, and the other one still gets the name of its part.
    twice = newmodule()
    evalimport(twice, :(@importrosmsg rosmessages_test/srv/Twice begin
        @override Request.MODE as FIRST_MODE
    end))
    @latest
    @test fieldtype(twice.Twice_Request, :first) === twice.FIRST_MODE.T && fieldtype(twice.Twice_Request, :second) === twice.MODE_REQUEST.T &&
        fieldtype(twice.Twice_Response, :mode) === twice.MODE_RESPONSE.T
    # A group explicitly keeping its name leaves the other part's group to be renamed, and either part can use the groups of the other.
    modes = newmodule()
    evalimport(modes, :(@importrosmsg rosmessages_test/srv/Modes begin
        @override Request.MODE as MODE
        @override Request.mode::MODE_RESPONSE.T
    end))
    @latest
    @test fieldtype(modes.Modes_Request, :mode) === modes.MODE_RESPONSE.T && fieldtype(modes.Modes_Response, :mode) === modes.MODE_RESPONSE.T &&
        isdefined(modes, :MODE)
    # The suggested rename selects the group by its type before renaming.
    taken_t = newmodule()
    Core.eval(taken_t, :(const T = :taken))
    @test contains(expansionerror(taken_t, :(@importrosmsg rosmessages_test/Both begin
        @override STATUS.T as T
    end)).msg, "`@override STATUS.T as NEW_NAME`")
    # A failed layout check of one part leaves the groups of both parts usable for a retry.
    retried = newmodule()
    @test_throws ArgumentError evalimport(retried, :(@importrosmsg rosmessages_test/srv/Modes as Broken begin
        @override Request.mode::UInt16
    end))
    evalimport(retried, :(@importrosmsg rosmessages_test/srv/Modes as Retried))
    @latest
    @test fieldtype(retried.Retried_Response, :mode) === retried.MODE_RESPONSE.T
    # A reused part defines no groups, so the other part keeps the plain group name.
    bound = newmodule()
    Core.eval(bound, :(mutable struct Modes_Request; mode::UInt8; end))
    ROSMessages.bindtype(bound, bound.Modes_Request, "rosmessages_test", "srv", "Modes_Request")
    evalimport(bound, :(@importrosmsg rosmessages_test/srv/Modes))
    @latest
    @test fieldtype(bound.Modes_Response, :mode) === bound.MODE.T

    aliases = newmodule()
    def = parse_definition("uint8 STATE_FIRST=1\nuint8 STATE_ALIAS=1", MsgName("rosmessages_test", "msg", "Aliases"), "aliases.msg", 10)
    Core.eval(aliases, :(struct Aliases end))
    Core.eval(aliases, :(ROSMessages.rosname(::Type{Aliases}) = "rosmessages_test/msg/Aliases"))
    context = ROSMessages.ImportContext(aliases)
    push!(context.bindings, :Aliases)
    code = ROSMessages.constantcode(context, :Aliases, def, NOCONSTANTS)
    @test first(code.definitions).args[2] == LineNumberNode(10, Symbol("aliases.msg"))
    Core.eval(aliases, Expr(:toplevel, code.definitions..., code.code...))
    @latest
    @test aliases.STATE.FIRST === aliases.STATE.ALIAS
    @test ROSMessages.EnumX.symbol_map(aliases.STATE.T) == [:FIRST => UInt8(1), :ALIAS => UInt8(1)]
    @test ROSMessages.groupmessage(aliases.STATE.T) == "rosmessages_test/msg/Aliases"
    @test isempty(ROSMessages.constantcode(ROSMessages.ImportContext(aliases), :Aliases, def, NOCONSTANTS).definitions)
    for (name, text) in (
        (MsgName("other", "msg", "Aliases"), "uint8 STATE_FIRST=1\nuint8 STATE_ALIAS=1"),
        (MsgName("rosmessages_test", "srv", "Aliases"), "uint8 STATE_FIRST=1\nuint8 STATE_ALIAS=1"),
        (MsgName("rosmessages_test", "msg", "Other"), "uint8 STATE_FIRST=1\nuint8 STATE_ALIAS=1"),
        (def.name, "uint16 STATE_FIRST=1\nuint16 STATE_ALIAS=1"),
        (def.name, "uint8 STATE_FIRST=1\nuint8 STATE_ALIAS=2"),
        (def.name, "uint8 STATE_FIRST=1\nuint8 STATE_OTHER=1"),
        (def.name, "uint8 STATE_ALIAS=1\nuint8 STATE_FIRST=1"))
        changed = parse_definition(text, name)
        @test_throws ArgumentError ROSMessages.constantcode(ROSMessages.ImportContext(aliases), :Aliases, changed, NOCONSTANTS)
    end

    foreign = newmodule()
    Core.eval(foreign, :(const STATE = $(QuoteNode(aliases.STATE))))
    @test_throws ArgumentError ROSMessages.constantcode(ROSMessages.ImportContext(foreign), :Aliases, def, NOCONSTANTS)

    type_name_module = newmodule()
    type_name_def = parse_definition("uint8 STATE_T=1\nuint8 STATE_OTHER=2",
        MsgName("rosmessages_test", "msg", "TypeName"), "type-name.msg")
    Core.eval(type_name_module, :(struct TypeName end))
    Core.eval(type_name_module, :(ROSMessages.rosname(::Type{TypeName}) = "rosmessages_test/msg/TypeName"))
    type_name_code = ROSMessages.constantcode(
        ROSMessages.ImportContext(type_name_module), :TypeName, type_name_def, NOCONSTANTS)
    @test sprint(ROSMessages.printcode, first(type_name_code.definitions)) == """
        ROSMessages.EnumX.@enumx T = T_ STATE::UInt8 begin
            T = 0x01
            OTHER = 0x02
        end"""
    Core.eval(type_name_module, Expr(:toplevel, type_name_code.definitions..., type_name_code.code...))
    @latest
    @test type_name_module.STATE.T == type_name_module.STATE.T_(1)
    @test isempty(ROSMessages.constantcode(
        ROSMessages.ImportContext(type_name_module), :TypeName, type_name_def, NOCONSTANTS).definitions)

    parametric = newmodule()
    evalimport(parametric, :(@importrosmsg immutable sensor_msgs/NavSatStatus as ParamStatus{T}))
    @latest
    @test ROSMessages.groupmessage(parametric.STATUS.T) == "sensor_msgs/msg/NavSatStatus"
    evalimport(parametric, :(@importrosmsg sensor_msgs/NavSatStatus as OrdinaryStatus))
    @latest
    @test Int8(parametric.STATUS.NO_FIX) == -1

    callsite = LineNumberNode(42, :source)
    source_context = ROSMessages.ImportContext(newmodule(), callsite)
    push!(source_context.bindings, :Aliases)
    source_code = ROSMessages.constantcode(source_context, :Aliases, def, NOCONSTANTS).definitions
    @test first(source_code).args[2] == callsite
    @test !contains(sprint(ROSMessages.printcode, first(source_code)), "#=")
end

@testset "Constant group base types" begin
    wide = newmodule()
    Core.eval(wide, :(primitive type Wide <: Unsigned 256 end))
    @latest
    @test all(ROSMessages.isgroupbasetype, (UInt8, Int128, wide.Wide))
    @test !any(ROSMessages.isgroupbasetype, (Bool, Float32, BigInt, Union{}, Integer))

    # The base type is the override expression as written.
    def = ROSMessages.parse_definition("uint16 FLAG_A = 1\nuint16 FLAG_B = 2\nuint16 FLAG_C = 4", ROSMessages.MsgName("p", "msg", "M"))
    constants = [(k, ROSMessages.Override(:(@override $(k.name)::Base.UInt128))) for k in def.constants]
    code = ROSMessages.constantcode(:M, def, constants).definitions
    @test ROSMessages.isgroupdefinition(first(code)) && first(code).args[4] == :(FLAG::Base.UInt128)
end

@testset "Constant group blocks" begin
    # The groups of a definition by name, with their member names and the name of the field they type.
    function blockgroups(text)
        def = parse_definition(text, MsgName("p", "msg", "M"))
        groups = ROSMessages.constantcode(:M, def, NOCONSTANTS).groups
        typed = Dict(g.prefix => def.fields[i].name for (i, g) in ROSMessages.fieldgroups(def, groups))
        return Dict(g.prefix => (first.(g.variants), get(typed, g.prefix, nothing)) for g in groups)
    end
    # A block ends where a value decreases, so `RELIABILITY_BEST_EFFORT` belongs to `RELIABILITY`, while `POWER_STATUS` and `POWER_HEALTH` stay apart.
    @test blockgroups("""
        uint8 RELIABILITY_SYSTEM_DEFAULT = 0
        uint8 RELIABILITY_RELIABLE = 1
        uint8 RELIABILITY_BEST_EFFORT = 2
        uint8 RELIABILITY_UNKNOWN = 3
        uint8 RELIABILITY_BEST_AVAILABLE = 4
        uint8 POWER_STATUS_OK = 0
        uint8 POWER_STATUS_LOW = 1
        uint8 POWER_HEALTH_GOOD = 0
        uint8 POWER_HEALTH_BAD = 1
        uint8 power_status
        uint8 power_health
        """) == Dict(
        :RELIABILITY => ([:SYSTEM_DEFAULT, :RELIABLE, :BEST_EFFORT, :UNKNOWN, :BEST_AVAILABLE], nothing),
        :POWER_STATUS => ([:OK, :LOW], :power_status),
        :POWER_HEALTH => ([:GOOD, :BAD], :power_health))
    # Without a shared prefix, the field directly after or before the constants names the group.
    @test blockgroups("byte OK=0\nbyte WARN=1\nbyte ERROR=2\n# comment\nbyte level\nstring name") ==
        Dict(:LEVEL => ([:OK, :WARN, :ERROR], :level))
    @test blockgroups("uint8 status\nuint8 PENDING = 0\nuint8 ACTIVE = 1\nstring text") == Dict(:STATUS => ([:PENDING, :ACTIVE], :status))
    # A group that no field name contains belongs to the adjacent field.
    @test blockgroups("int8 ERROR_NONE=0\nint8 ERROR_REJECTED=1\nint8 return_code") == Dict(:ERROR => ([:NONE, :REJECTED], :return_code))
    # No group without a shared prefix or an adjacent field of the type, and none across a field or a decreasing value.
    @test isempty(blockgroups("""
        int32 ARROW=0
        int32 LINE_STRIP=4
        int32 LINE_LIST=5

        int32 ADD=0
        int32 MODIFY=0
        std_msgs/Header header
        int32 id
        int32 type
        """))
    @test isempty(blockgroups("uint8 MODE_A=1\nuint8 mode\nuint8 MODE_B=2\nstring name"))
    # An equal value continues a block as an alias unless both names have different prefixes.
    @test blockgroups("uint8 SPHERE_RADIUS=0\nuint8 CYLINDER_HEIGHT=0\nuint8 CYLINDER_RADIUS=1") == Dict(:CYLINDER => ([:HEIGHT, :RADIUS], nothing))
    @test blockgroups("uint8 STATE_FIRST=1\nuint8 STATE_ALIAS=1") == Dict(:STATE => ([:FIRST, :ALIAS], nothing))
    @test blockgroups("int32 ADD=0\nint32 MODIFY=0\nint32 DELETE=2\nint32 id\nint32 action  # Either ADD or DELETE.") ==
        Dict(:ACTION => ([:ADD, :MODIFY, :DELETE], :action))
    # The prefix of a block is the common prefix of its constants so far, which an alias needs to extend.
    @test blockgroups("uint8 POWER_STATE_OFF=0\nuint8 POWER_STATE_ON=1\nuint8 POWER_HEALTH_OK=1\nuint8 POWER_HEALTH_BAD=2\nuint8 power_state\nuint8 power_health") ==
        Dict(:POWER_STATE => ([:OFF, :ON], :power_state), :POWER_HEALTH => ([:OK, :BAD], :power_health))
    # The first all-uppercase word of a field comment names a constant of the group, if the field has the type of the group.
    @test blockgroups("""
        int32 CIRCLE=0
        int32 POINTS=4

        int32 ADD=0
        int32 REMOVE=1

        std_msgs/Header header
        int32 id
        # One of the above types, e.g. CIRCLE.
        int32 type
        int32 action  # Either ADD or REMOVE.
        float32 scale  # The size of a CIRCLE.
        """) == Dict(:TYPE => ([:CIRCLE, :POINTS], :type), :ACTION => ([:ADD, :REMOVE], :action))
    # The only field of the type of the only group of that type holds its values.
    @test blockgroups("uint8 DEBUG=10\nuint8 INFO=20\nbuiltin_interfaces/Time stamp\nuint8 level\nstring name") ==
        Dict(:LEVEL => ([:DEBUG, :INFO], :level))
    @test isempty(blockgroups("uint8 OK=0\nuint8 FAIL=1\nuint8 LOW=0\nuint8 HIGH=1\nstring name\nuint8 value"))
    # The first word of the comment directly above a block names its field, if the field has the type of the group.
    @test blockgroups("""
        # fix_type codes
        uint8 NO_FIX=0
        uint8 FIX_2D=2
        uint8 TIME_FIX=5

        # carr_soln codes
        uint8 NO_RTK=0
        uint8 RTK_FIX=2

        std_msgs/Header header
        uint8 fix_type
        uint8 carr_soln
        """) == Dict(:FIX_TYPE => ([:NO_FIX, :FIX_2D, :TIME_FIX], :fix_type), :CARR_SOLN => ([:NO_RTK, :RTK_FIX], :carr_soln))
    @test isempty(blockgroups("# name codes\nuint8 OK=0\nuint8 FAIL=1\nstring name\nuint8 a\nuint8 b"))
    # A listed field of another type does not hide the others.
    @test blockgroups("# text, mode codes\nuint8 OK=0\nuint8 FAIL=1\nstring text\nuint8 mode\nuint8 other") == Dict(:MODE => ([:OK, :FAIL], :mode))
    # A comment listing several fields links the block to all of them.
    def = parse_definition("""
        # pl_pos_valid, pl_vel_valid and pl_time_valid codes
        uint8 PL_INVALID=0
        uint8 PL_VALID=1
        float64 tow
        uint8 pl_pos_valid
        uint8 pl_vel_valid
        uint8 pl_time_valid
        uint8 other
        """, MsgName("p", "msg", "M"))
    typed = ROSMessages.fieldgroups(def, ROSMessages.constantcode(:M, def, NOCONSTANTS).groups)
    @test sort([def.fields[i].name for i in keys(typed)]) == [:pl_pos_valid, :pl_time_valid, :pl_vel_valid]
    # Every field whose comment names a constant of the group holds its values.
    def = parse_definition("uint8 MODE_UP=0\nuint8 MODE_DOWN=1\nfloat64 x\nuint8 mode # MODE_UP\nuint8 fallback # MODE_DOWN", MsgName("p", "msg", "M"))
    typed = ROSMessages.fieldgroups(def, ROSMessages.constantcode(:M, def, NOCONSTANTS).groups)
    @test sort([def.fields[i].name for i in keys(typed)]) == [:fallback, :mode]
    # A linked field takes precedence over a closer field that the group name fits.
    @test blockgroups("uint8 OLD=0\nuint8 NEW=1\nuint8 state_flags\nuint8 state # OLD or NEW") == Dict(:STATE => ([:OLD, :NEW], :state))
    # A group name that would be one of its members forms no group.
    @test isempty(blockgroups("uint8 STATE=0\nuint8 READY=1\nuint8 state"))
end

@testset "Bit flag groups" begin
    for (T, values, bitflags) in ((UInt16, [0, 1, 2, 4, 8], true),
                                  (UInt8, [1, 2, 4], true),
                                  (UInt8, [0, 2], true),
                                  (UInt8, [8, 2, 0], true),     # any order
                                  (UInt8, [0, 1, 2], false),    # consecutive
                                  (UInt8, [1, 2], false),       # consecutive
                                  (UInt8, [1, 3, 4], false),    # 3 is no power of two
                                  (UInt8, [1, 4, 4], false),    # duplicate
                                  (Int8, [0, 1, 2, 4, 8], false))
        @test ROSMessages.isbitflaggroup(T.(values)) == bitflags
    end
    @test !ROSMessages.isbitflaggroup(UInt8[])

    # A suffix that is no identifier becomes a member like `var"1HZ"`.
    def = ROSMessages.parse_definition("uint8 RATE_1HZ = 1\nuint8 RATE_FAST = 4", ROSMessages.MsgName("p", "msg", "M"))
    code = ROSMessages.constantcode(:M, def, NOCONSTANTS)
    @test first(code.definitions).args[1] == ROSMessages.bitflagx_macro()
    @test contains(sprint(ROSMessages.printcode, first(code.definitions)), "var\"1HZ\" = 0x01")
    rate_module = newmodule()
    Core.eval(rate_module, :(struct M end))
    Core.eval(rate_module, Expr(:toplevel, code.definitions..., code.code...))
    @latest
    @test Integer(getproperty(rate_module.RATE, Symbol("1HZ")) | rate_module.RATE.FAST) === 0x05

    m = newmodule()
    evalimport(m, :(@importrosmsg immutable sensor_msgs/NavSatStatus as Status))
    evalimport(m, :(@importrosmsg sensor_msgs/NavSatFix))
    @latest
    @test m.SERVICE.T <: ROSMessages.BitFlags.BitFlag && m.STATUS.T <: Enum && m.COVARIANCE_TYPE.T <: Enum
    @test UInt16(m.SERVICE.GPS | m.SERVICE.GALILEO) == 0x0009
    @test ROSMessages.groupmessage(m.SERVICE.T) == "sensor_msgs/msg/NavSatStatus"
    # A second import of the same ROS type reuses the bit flags.
    evalimport(m, :(@importrosmsg sensor_msgs/NavSatStatus as MutableStatus))
    @latest
    @test UInt16(m.SERVICE.COMPASS) == 0x0004

    name = MsgName("sensor_msgs", "msg", "NavSatStatus")
    context = ROSMessages.ImportContext(m)
    for text in ("uint16 SERVICE_GPS=1\nuint16 SERVICE_GLONASS=4", "uint8 SERVICE_GPS=1\nuint8 SERVICE_GLONASS=4")
        err = try
            ROSMessages.constantcode(context, :Status, parse_definition(text, name), NOCONSTANTS)
            nothing
        catch e
            e isa ArgumentError || rethrow()
            e
        end
        @test err isa ArgumentError && contains(err.msg, "BitFlags flag `SERVICE`")
    end

    type_name_module = newmodule()
    type_name_def = parse_definition("uint8 FLAG_T=1\nuint8 FLAG_OTHER=4", MsgName("rosmessages_test", "msg", "FlagName"))
    Core.eval(type_name_module, :(struct FlagName end))
    Core.eval(type_name_module, :(ROSMessages.rosname(::Type{FlagName}) = "rosmessages_test/msg/FlagName"))
    type_name_code = ROSMessages.constantcode(ROSMessages.ImportContext(type_name_module), :FlagName, type_name_def, NOCONSTANTS)
    @test sprint(ROSMessages.printcode, first(type_name_code.definitions)) == """
        ROSMessages.BitFlags.@bitflagx T = T_ FLAG::UInt8 begin
            T = 0x01
            OTHER = 0x04
        end"""
    Core.eval(type_name_module, Expr(:toplevel, type_name_code.definitions..., type_name_code.code...))
    @latest
    @test type_name_module.FLAG.T | type_name_module.FLAG.OTHER == type_name_module.FLAG.T_(5)
    @test isempty(ROSMessages.constantcode(ROSMessages.ImportContext(type_name_module), :FlagName, type_name_def, NOCONSTANTS).definitions)
end

@testset "Constant group field types" begin
    m = newmodule()
    evalimport(m, :(@importrosmsg immutable sensor_msgs/NavSatStatus as Status))
    evalimport(m, :(@importrosmsg sensor_msgs/NavSatFix))
    @latest
    @test fieldtype(m.Status, :status) === m.STATUS.T && fieldtype(m.Status, :service) === m.SERVICE.T
    @test fieldtype(m.NavSatFix, :position_covariance_type) === m.COVARIANCE_TYPE.T
    @test m.Status().status === m.STATUS.UNKNOWN && m.Status().service === m.SERVICE.UNKNOWN
    @test m.Status(service = m.SERVICE.GPS | m.SERVICE.GALILEO).service == m.SERVICE.GPS | m.SERVICE.GALILEO

    # An override can set the group type, replace it, or rename the field and keep it.
    overridden = newmodule()
    evalimport(overridden, :(@importrosmsg immutable sensor_msgs/NavSatStatus as Status begin
        @override status as state::STATUS.T = STATUS.FIX
        @override service::UInt16
    end))
    @latest
    @test fieldtype(overridden.Status, :state) === overridden.STATUS.T && overridden.Status().state === overridden.STATUS.FIX
    @test fieldtype(overridden.Status, :service) === UInt16 && overridden.Status().service === 0x0000
    # Without a default, an override gets the ROS default, converted or as bits of an enum or bit flag type.
    widened = newmodule()
    evalimport(widened, :(@importrosmsg immutable sensor_msgs/NavSatStatus as Status begin
        @override status::STATUS.T
        @override service::SERVICE.T
    end))
    @latest
    @test widened.Status().status === widened.STATUS.UNKNOWN && widened.Status().service === widened.SERVICE.UNKNOWN
    renamed = newmodule()
    evalimport(renamed, :(@importrosmsg immutable sensor_msgs/NavSatStatus as Status begin
        @override status as state
    end))
    @latest
    @test fieldtype(renamed.Status, :state) === renamed.STATUS.T

    definefile(joinpath(PREFIX, "share", "rosmessages_test", "msg", "Modes.msg"), """
        uint8 MODE_OFF = 0
        uint8 MODE_ON = 1
        uint8[2] modes [1, 0]
        float64 mode_time
        uint8 LEVEL_LOW = 0
        uint8 LEVEL_HIGH = 1
        uint8[] levels
        uint8 last_mode
        uint8 POWER_STATUS_OK = 0
        uint8 POWER_STATUS_LOW = 1
        uint8 POWER_HEALTH_GOOD = 0
        uint8 POWER_HEALTH_BAD = 1
        uint8 power_status
        uint8 power_health
        uint8 STATE_A = 1
        uint8 STATE_B = 2
        uint8 state
        """)
    modes = newmodule()
    evalimport(modes, :(@importrosmsg immutable rosmessages_test/Modes))
    @latest
    Modes = modes.Modes
    @test fieldtype(Modes, :modes) === SVector{2, modes.MODE.T} && Modes().modes == SVector(modes.MODE.ON, modes.MODE.OFF)
    @test fieldtype(Modes, :levels) === Sequence{modes.LEVEL.T}
    # A field of another type does not fit, and of several fitting fields the closest one wins.
    @test fieldtype(Modes, :mode_time) === Float64 && fieldtype(Modes, :last_mode) === UInt8
    # Groups with overlapping values stay apart.
    @test fieldtype(Modes, :power_status) === modes.POWER_STATUS.T && fieldtype(Modes, :power_health) === modes.POWER_HEALTH.T
    # The default keeps the bits of the ROS default, which need not be a member.
    @test fieldtype(Modes, :state) === modes.STATE.T && UInt8(Modes().state) === 0x00
end

@testset "Enum groups in nested imports" begin
    share = joinpath(PREFIX, "share", "rosmessages_test")
    definefile(joinpath(share, "msg", "SharedEnum.msg"),
        "uint8 STATE_FIRST=1\nuint8 STATE_ALIAS=1\nuint8 value\n")
    definefile(joinpath(share, "msg", "Left.msg"), "SharedEnum shared\n")
    definefile(joinpath(share, "msg", "Right.msg"), "SharedEnum shared\n")
    definefile(joinpath(share, "msg", "Diamond.msg"), "Left left\nRight right\n")
    definefile(joinpath(share, "srv", "Shared.srv"), "SharedEnum input\n---\nSharedEnum output\n")
    for name in ("First", "Second")
        definefile(joinpath(share, "msg", "$name.msg"), "uint8 MODE_A=1\nuint8 MODE_B=2\nuint8 value\n")
    end
    definefile(joinpath(share, "msg", "Collision.msg"), "First first\nSecond second\n")
    definefile(joinpath(share, "msg", "CollisionReversed.msg"), "Second second\nFirst first\n")

    diamond = newmodule()
    evalimport(diamond, :(@importrosmsg rosmessages_test/Diamond))
    @latest
    @test fieldtype(diamond.Left, :shared) === fieldtype(diamond.Right, :shared) === diamond.SharedEnum
    @test diamond.STATE.FIRST === diamond.STATE.ALIAS
    @test ROSMessages.groupmessage(diamond.STATE.T) == "rosmessages_test/msg/SharedEnum"

    service = newmodule()
    evalimport(service, :(@importrosmsg rosmessages_test/srv/Shared))
    @latest
    @test fieldtype(service.Shared_Request, :input) === fieldtype(service.Shared_Response, :output) === service.SharedEnum
    @test service.STATE.FIRST === service.STATE.ALIAS

    for name in (:Collision, :CollisionReversed)
        m = newmodule()
        err = expansionerror(m, :(@importrosmsg $(Expr(:call, :/, :rosmessages_test, name))))
        @test err isa ArgumentError && contains(err.msg, "EnumX enum `MODE`")
        @test !isdefined(m, :MODE)
    end
end

@testset "Generated file" begin
    dir = mktempdir()
    source = joinpath(dir, "source.jl")
    file = joinpath(dir, "gen", "Vec.jl")
    location = LineNumberNode(1, Symbol(source))
    spec = ROSMessages.ImportSpec((:(std_msgs/Header in "gen/Header.jl"),), location)
    @test spec.file == joinpath(dir, "gen", "Header.jl")
    spec = ROSMessages.ImportSpec((:(std_msgs/Header), :as, :(Stamped{T} <: AbstractVector{T} in "gen/Stamped.jl")), location)
    @test spec.file == joinpath(dir, "gen", "Stamped.jl") && spec.type.params == [:T] &&
        spec.type.supertype == :(AbstractVector{T})
    absolute_file = joinpath(dir, "Absolute.jl")
    spec = ROSMessages.ImportSpec((Expr(:call, :in, :(std_msgs/Header), absolute_file),), location)
    @test spec.file == absolute_file
    importcode(value) = """
        const L = 2
        @importrosmsg geometry_msgs/Vector3 as Vec in "gen/Vec.jl" begin
            @override (x, y) as xy::NTuple{L, Float64} = ntuple(_ -> $value, L)
        end
        Base.length(::Type{Vec}) = L
        """
    write(source, importcode(1.0))
    m = newmodule()
    Base.include(m, source)
    @latest
    @test m.Vec().xy == (1.0, 1.0) && length(m.Vec) == 2
    text = read(file, String)
    @test text == """
        # This file is generated by `@importrosmsg` in ../source.jl from geometry_msgs/msg/Vector3.msg.
        # Do not edit it: `@importrosmsg` overwrites it whenever the generated content changes.

        ROSMessages.@kwdef! mutable struct Vec
            xy::NTuple{L, Float64} = ntuple(_ -> 1.0, L)
            z::Float64 = 0.0
        end
        """
    @test !contains(text, "check_layout") && !contains(text, "Base.hash") && !contains(text, "ROSMessages.rosname")
    @test ROSMessages.rosname(m.Vec) == "geometry_msgs/msg/Vector3"
    @test m.Vec() == m.Vec() && isequal(m.Vec(), m.Vec()) && hash(m.Vec()) == hash(m.Vec())
    @test copy!(m.Vec(), m.Vec(z = 3.0)).z == 3.0
    @test getfield(m, :Vec!)(m.Vec(); z = 4.0).z == 4.0
    # Without changes, the file is not written, which would fail for a read-only file.
    chmod(file, 0o444)
    Base.include(newmodule(), source)
    @test read(file, String) == text
    chmod(file, 0o644)
    write(source, importcode(2.0))
    m = newmodule()
    Base.include(m, source)
    @latest
    @test m.Vec().xy == (2.0, 2.0)
    @test contains(read(file, String), "ntuple(_ -> 2.0, L)")
    # Evaluating the import a second time defines nothing, as the types exist.
    Base.include(m, source)

    managed_source = joinpath(dir, "managed_source.jl")
    managed_file = joinpath(dir, "gen", "ManagedHeader.jl")
    write(managed_source, """
        @importrosmsg immutable std_msgs/Header as ManagedHeader in "gen/ManagedHeader.jl" begin
            @override frame_id as renamed::Managed
        end
        """)
    managed_module = newmodule()
    Core.eval(managed_module, :(struct Managed; value::String; size::UInt; capacity::UInt; end))
    err = try
        Base.include(managed_module, managed_source)
        nothing
    catch e
        e isa LoadError || rethrow()
        e
    end
    @test err isa LoadError && contains(sprint(showerror, err), "isbits") && contains(sprint(showerror, err), "frame_id")
    # A rejected type writes no file.
    @test !isfile(managed_file)
    # An unusable path fails before any type is defined, so a retry after fixing it defines the type and writes the file.
    blocked_source = joinpath(dir, "blocked_source.jl")
    write(joinpath(dir, "blocked"), "")
    write(blocked_source, "@importrosmsg builtin_interfaces/Time as BlockedStamp in \"blocked/BlockedStamp.jl\"\n")
    blocked_module = newmodule()
    @test_throws LoadError Base.include(blocked_module, blocked_source)
    rm(joinpath(dir, "blocked"))
    Base.include(blocked_module, blocked_source)
    @test isfile(joinpath(dir, "blocked", "BlockedStamp.jl"))
    mkpath(joinpath(dir, "gen", "Directory.jl"))
    write(blocked_source, "@importrosmsg builtin_interfaces/Time as DirectoryStamp in \"gen/Directory.jl\"\n")
    err = try
        Base.include(newmodule(), blocked_source)
        nothing
    catch e
        e isa LoadError || rethrow()
        e
    end
    @test err isa LoadError && contains(sprint(showerror, err), "is a directory, not a file to generate")

    deferred_module = newmodule()
    deferred_file = joinpath(dir, "gen", "Deferred.jl")
    ex = Meta.parse("@importrosmsg immutable rosmessages_test/Bytes as Deferred in \"gen/Deferred.jl\"")
    ex.args[2] = LineNumberNode(1, Symbol(source))
    expanded = macroexpand(deferred_module, ex)
    write(deferred_file, "error(\"the generated file was executed\")\n")
    Core.eval(deferred_module, expanded)
    @latest
    @test ROSMessages.rosname(deferred_module.Deferred) == "rosmessages_test/msg/Bytes"

    param_source = joinpath(dir, "param_source.jl")
    param_file = joinpath(dir, "gen", "ByteVector.jl")
    write(param_source, """
        @importrosmsg immutable rosmessages_test/Bytes as ByteVector{T} <: AbstractVector{T} in "gen/ByteVector.jl"
        """)
    param_module = newmodule()
    Base.include(param_module, param_source)
    @latest
    @test param_module.ByteVector{UInt8} <: AbstractVector{UInt8}
    @test ROSMessages.rosname(param_module.ByteVector{UInt8}) == "rosmessages_test/msg/Bytes"
    @test contains(read(param_file, String), "struct ByteVector{T} <: AbstractVector{T}")

    service_source = joinpath(dir, "service_source.jl")
    service_file = joinpath(dir, "gen", "Echo.jl")
    write(service_source, "@importrosmsg rosmessages_test/srv/Echo in \"gen/Echo.jl\"\n")
    service_module = newmodule()
    Base.include(service_module, service_source)
    @latest
    @test ROSMessages.rosname(service_module.Echo_Request) == "rosmessages_test/srv/Echo_Request"
    @test ROSMessages.rosname(service_module.Echo_Response) == "rosmessages_test/srv/Echo_Response"
    service_text = read(service_file, String)
    @test contains(service_text, "struct Echo_Request") && contains(service_text, "struct Echo_Response") &&
        !contains(service_text, "service_typesupport")

    share = joinpath(PREFIX, "share", "rosmessages_test", "msg")
    definefile(joinpath(share, "ChildWithConstant.msg"), "uint8 VALUE=1\nuint8 data\n")
    definefile(joinpath(share, "ParentWithConstant.msg"), "ChildWithConstant child\nuint8 data\n")
    nested_source = joinpath(dir, "nested_source.jl")
    nested_file = joinpath(dir, "gen", "Parent.jl")
    write(nested_source, """
        @importrosmsg immutable rosmessages_test/ParentWithConstant as Parent in "gen/Parent.jl" begin
            @override data::typeof(ChildWithConstant.VALUE)
        end
        """)
    nested_module = newmodule()
    Base.include(nested_module, nested_source)
    @latest
    @test fieldtype(nested_module.Parent, :data) === UInt8
    @test nested_module.ChildWithConstant.VALUE === UInt8(1)
    @test !contains(read(nested_file, String), "Base.getproperty")

    constant_source = joinpath(dir, "constant_source.jl")
    constant_file = joinpath(dir, "gen", "Mixed.jl")
    write(constant_source, """
        @importrosmsg rosmessages_test/Mixed in "gen/Mixed.jl" begin
            @override KIND_A as KIND
        end
        """)
    constant_module = newmodule()
    Base.include(constant_module, constant_source)
    @latest
    @test constant_module.KIND === UInt8(1)
    @test !contains(read(constant_file, String), "KIND =")

    definefile(joinpath(share, "Spelled.msg"), "float64 a\nfloat64 b\nfloat64 c\nfloat64 d\nfloat64 e\nfloat64[2] f\nfloat64 g\nfloat64 h\nfloat64 i\nfloat64 j\nfloat64 k\nfloat64 l\nfloat64 n\n")
    spelled_source = joinpath(dir, "spelled_source.jl")
    spelled_file = joinpath(dir, "gen", "Spelled.jl")
    write(spelled_source, """
        const m = 1.0
        const s = 2.0
        macro fieldtype64()
            return :Float64
        end
        @importrosmsg rosmessages_test/Spelled in "gen/Spelled.jl" begin
            @override a = 0.0m/s  # in m/s
            @override b =
                2 * pi / 3
            @override c = length("a#b") * m  # "#" in a string
            @override d = (1.0 +
                m)
            @override e::typeof(0.0u"m") = NaN * u"m"
            @override f::SVector{2, typeof(0.0u"m")} = zeros(SVector{2, typeof(0.0u"m")})
            @override(g = 2m/s)
            @override h::typeof((; v = 2m/s).v) = 2 * m / s
            @override i = 0.5m/s  # like 0.5 * m / s
            @override j::@fieldtype64
            @override k::(true ? Float64 : Float32)
            @override l::typeof(0.0u"m") = 0.0u"m"; @override n::typeof(0.0 * u"m") = 0.0 * u"m"
        end
        @importrosmsg rosmessages_test/Spelled as Compact in "gen/Compact.jl" begin @override a = 0.0m/s end
        """)
    spelled_module = newmodule()
    Base.include(spelled_module, spelled_source)
    @latest
    @test spelled_module.Spelled().c == 3.0
    @test contains(read(spelled_file, String), """
            a::Float64 = 0.0m/s
            b::Float64 = 2 * pi / 3
            c::Float64 = length("a#b") * m
            d::Float64 = 1.0 + m
            e::typeof(0.0u"m") = NaN * u"m"
            f::SVector{2, typeof(0.0u"m")} = zeros(SVector{2, typeof(0.0u"m")})
            g::Float64 = 2m/s
            h::typeof((; v = 2m/s).v) = 2 * m / s
            i::Float64 = 0.5m/s
            j::(@fieldtype64) = ROSMessages.overridedefault((@fieldtype64), Float64(0.0))
            k::(true ? Float64 : Float32) = ROSMessages.overridedefault((true ? Float64 : Float32), Float64(0.0))
            l::typeof(0.0u"m") = 0.0u"m"
            n::typeof(0.0 * u"m") = 0.0 * u"m"
        end
        """)
    # The generated file defines the same field types when included.
    included = newmodule()
    Base.include_string(included, "const m = 1.0\nconst s = 2.0\nmacro fieldtype64()\n    return :Float64\nend\n")
    Base.include(included, spelled_file)
    @latest
    @test fieldtypes(included.Spelled) == fieldtypes(spelled_module.Spelled)
    @test contains(read(joinpath(dir, "gen", "Compact.jl"), String), "a::Float64 = 0.0m/s\n")

    enum_source = joinpath(dir, "enum_source.jl")
    enum_file = joinpath(dir, "gen", "Status.jl")
    write(enum_source, "@importrosmsg sensor_msgs/NavSatStatus as Status in \"gen/Status.jl\"\n")
    enum_module = newmodule()
    Base.include(enum_module, enum_source)
    @latest
    @test UInt16(enum_module.SERVICE.GPS) == 1
    enum_text = read(enum_file, String)
    @test !contains(enum_text, "#=")
    @test contains(enum_text, """
        ROSMessages.EnumX.@enumx T = T STATUS::Int8 begin
            UNKNOWN = -2
            NO_FIX = -1
            FIX = 0
            SBAS_FIX = 1
            GBAS_FIX = 2
        end

        ROSMessages.BitFlags.@bitflagx T = T SERVICE::UInt16 begin
            UNKNOWN = 0x0000
            GPS = 0x0001
            GLONASS = 0x0002
            COMPASS = 0x0004
            GALILEO = 0x0008
        end

        ROSMessages.@kwdef! mutable struct Status
            status::STATUS.T = STATUS.UNKNOWN
            service::SERVICE.T = SERVICE.UNKNOWN
        end
        """)
    @test !contains(enum_text, "groupmessage") && !contains(enum_text, "check_layout")
    @test ROSMessages.groupmessage(enum_module.SERVICE.T) == "sensor_msgs/msg/NavSatStatus"
    evalimport(enum_module, :(@importrosmsg immutable sensor_msgs/NavSatStatus as OtherStatus))
    @latest
    @test UInt16(enum_module.SERVICE.GPS) == 1
end

# The examples in the docstrings read the message definitions of the test prefix and name everything but the exported API with the `ROSMessages.` prefix.
@testset "Doctests" begin
    DocMeta.setdocmeta!(ROSMessages, :DocTestSetup, :(using ROSMessages); recursive = true)
    doctest(ROSMessages; manual = false)
end

# The examples of the functions calling the C libraries of the installed messages, which the doctests do not run.
@testset "C functions of installed messages" begin
    libraries = ("libstd_msgs__rosidl_generator_c", "libstd_msgs__rosidl_typesupport_c", "libexample_interfaces__rosidl_typesupport_c")
    if any(l -> isnothing(Base.Libc.Libdl.dlopen(l; throw_error = false)), libraries)
        @test_skip "no installed ROS message libraries"
    else
        m = newmodule()
        evalimport(m, :(@importrosmsg std_msgs/Header))
        evalimport(m, :(@importrosmsg example_interfaces/srv/AddTwoInts))
        evalimport(m, :(@importrosmsg mutable std_msgs/String as Str))
        @latest
        @test ROSMessages.typesupport(m.Header) != C_NULL
        @test ROSMessages.service_typesupport(m.AddTwoInts_Request) != C_NULL
        x = m.Str()
        ROSMessages.init!(x)
        @test (x.data.size, x.data.capacity) == (0, 1)
        ROSMessages.fini!(x)
        @test x.data.capacity == 0
    end
end

# Compare the layouts computed from the definitions with the C headers of all installed messages and service parts.
@testset "C layout of installed messages" begin
    prefixes = INSTALLED_PREFIXES
    names = MsgName[]
    for prefix in prefixes, (dir, _, files) in walkdir(joinpath(prefix, "share")), f in files
        interface = basename(dir)
        package = basename(dirname(dir))
        isdir(joinpath(prefix, "include", package)) || continue
        if interface == "msg" && endswith(f, ".msg")
            push!(names, MsgName(package, "msg", chop(f; tail = 4)))
        elseif interface == "srv" && endswith(f, ".srv")
            append!(names, MsgName(package, "srv", chop(f; tail = 4) * suffix) for suffix in ("_Request", "_Response"))
        end
    end
    unique!(names)
    cc = Sys.which("cc")
    if isempty(names)
        @test_skip "no installed ROS message headers"
    elseif isnothing(cc)
        @test_skip "no C compiler"
    else
        definitions = Dict{MsgName, ROSMessages.Definition}()
        definition(n) = get!(() -> read_definition(n), definitions, n)
        asserts = String[]
        withenv("AMENT_PREFIX_PATH" => join(prefixes, ':')) do
            for name in names
                def = definition(name)
                layout = clayout(def, definition)
                c = "$(name.package)__$(name.interface)__$(name.name)"
                push!(asserts, "_Static_assert(sizeof($c) == $(layout.size), \"$c\");")
                push!(asserts, "_Static_assert(_Alignof($c) == $(layout.alignment), \"$c alignment\");")
                append!(asserts, ("_Static_assert(offsetof($c, $(f.name)) == $(fieldlayout.offset), \"$c.$(f.name)\");" for (f, fieldlayout) in zip(def.fields, layout.fields)))
            end
        end
        flags = String[]
        includes = String[]
        for prefix in prefixes
            include = joinpath(prefix, "include")
            isdir(include) || continue
            append!(flags, ("-I$d" for d in readdir(include; join = true) if isdir(d)))
            for package in unique(n.package for n in names), interface in ("msg", "srv")
                detail = joinpath(include, package, package, interface, "detail")
                isdir(detail) && append!(includes, ("#include <$package/$interface/detail/$f>" for f in readdir(detail) if endswith(f, "__struct.h")))
            end
        end
        output = IOBuffer()
        source = IOBuffer(join(["#include <stddef.h>"; includes; asserts], '\n'))
        ok = success(pipeline(`$cc -fsyntax-only -x c $flags -`; stdin = source, stdout = output, stderr = output))
        ok || println(String(take!(output)))
        @test ok
    end
end

# Serialization calls the C libraries of the ROS middleware and of the installed messages.
@testset "Serialization" begin
    libraries = ("librcutils", "librmw_implementation", "libstd_msgs__rosidl_typesupport_c", "libsensor_msgs__rosidl_typesupport_c")
    if any(l -> isnothing(Base.Libc.Libdl.dlopen(l; throw_error = false)), libraries)
        @test_skip "no installed ROS middleware and messages"
    else
        frame = "ab"
        s = ROSMessages.SerializedMessage()
        @test isempty(s)
        GC.@preserve frame ROSMessages.serialize!(s, Header(Time(1, 2), ROSString(frame)))
        @test s == UInt8[0, 1, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 'a', 'b', 0]

        x = NavSatFix()
        ROSMessages.init!(x)
        # The same buffer and message are reused for a longer string.
        for frame in ("gnss", "a longer frame name")
            fix = NavSatFix(; latitude = 52.4, longitude = 9.67, altitude = 52.9,
                position_covariance = SVector{9}(1.0:9.0), position_covariance_type = COVARIANCE_TYPE.DIAGONAL_KNOWN)
            fix.header = Header(Time(17, 42), ROSString(frame))
            GC.@preserve frame begin
                @test ROSMessages.serialize!(s, fix) === s
                @test ROSMessages.deserialize!(x, s) === x
                @test x == fix
            end
        end
        bytes = collect(s)
        # A buffer that held a longer message gives the same bytes as a new one, including the padding.
        fresh = ROSMessages.SerializedMessage()
        short, frame = NavSatFix(; altitude = 1.0), "g"
        short.header = Header(Time(3, 4), ROSString(frame))
        GC.@preserve frame begin
            ROSMessages.serialize!(s, short)
            ROSMessages.serialize!(fresh, short)
        end
        @test s == fresh
        ROSMessages.fini!(fresh)
        ROSMessages.deserialize!(x, bytes)
        @test @allocated(ROSMessages.deserialize!(x, bytes)) == 0
        @test @allocated(ROSMessages.serialize!(s, x)) == 0

        @test_throws ErrorException ROSMessages.deserialize!(x, bytes[1:20])
        @test_throws ArgumentError ROSMessages.deserialize!(x.header, bytes)
        @test unsafe_string(ROSMessages.deserialize!(x, bytes).header.frame_id) == "a longer frame name"

        # rosidl installs the type hashes of a message with its description since Iron.
        files = filter(isfile, [joinpath(p, "share", "sensor_msgs", "msg", "NavSatFix.json") for p in INSTALLED_PREFIXES])
        if isempty(files)
            @test isnothing(ROSMessages.typehash(NavSatFix))
        else
            description = read(first(files), String)
            expected = match(r"\"type_name\": \"sensor_msgs/msg/NavSatFix\",\s*\"hash_string\": \"(RIHS\w+)\"", description)[1]
            @test ROSMessages.typehash(NavSatFix) == expected
        end

        ROSMessages.fini!(x)
        ROSMessages.fini!(s)
        @test isempty(s) && s.capacity == 0
        ROSMessages.fini!(s)
        @test isempty(s)
    end
end
