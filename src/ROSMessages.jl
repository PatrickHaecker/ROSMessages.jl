module ROSMessages

export @importrosmsg, @override, @kwdef!
export ROSString, ROSU16String, Sequence, Empty

using Base.Meta: isexpr
# Generated files keep the spelling of override types and defaults, which only the source ranges of the parser's syntax nodes provide.
using Base: JuliaSyntax
using BitFlags: BitFlags
using EnumX: EnumX
# ROS arrays are represented as `SVector`s, which have the same bit representation, which is crucially important, and provide the optimizations of `StaticArrays.jl` for arrays of primitive types.
using StaticArrays: SVector

include("reconstructor.jl")
include("memory.jl")
include("parse.jl")
include("layout.jl")
include("override.jl")
include("generate.jl")
include("serialize.jl")

end
