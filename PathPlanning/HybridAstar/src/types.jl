
using Parameters
using LinearAlgebra
using Plots
using Interpolations


@with_kw mutable struct HybridAstarNode
    parent::Union{Int, Nothing}= nothing
    states::Vector{Float64} = Vector{Float64}[]   # continuous state [x, y, ψ] (not snapped to the grid)
    index::Int64 = 0         # grid cell of the node (used only to prune duplicates)
    g::Float64 = 0
    h::Float64 = 0
    f::Float64 = 0
    prim::Int64 = 0          # motion primitive (column of paths_candi) that leads from the parent to this node
end
Base.isless(a::HybridAstarNode, b::HybridAstarNode) = isless(a.f, b.f)

@with_kw mutable struct HybridAstarSettings
    vehicle_size::Vector{Float64} = Vector{Float64}[] # length, width
    starting_states::Vector{Float64} = Vector{Float64}[]
    ending_states::Vector{Float64} = Vector{Float64}[]
    starting_real::Vector{Float64} = Vector{Float64}[]
    ending_real::Vector{Float64} = Vector{Float64}[]
    obstacle_list::Vector{Vector{Float64}} = Vector{Vector{Float64}}[]
    gear_set::Vector{Float64} = Vector{Float64}[]
    steer_set::Vector{Float64} = Vector{Float64}[]
    states_candi = Matrix{Any}[]
    paths_candi = Matrix{Any}[]
    stbound = Matrix{Any}[]
    resolutions::Vector{Float64} = Vector{Float64}[]
    num_steer::Int32 = 0
    num_gear::Int32 = 0
    num_states::Int32 = 0
    num_neighbors::Int32 = 0
    use_astar::Bool = false
    draw_fig::Bool = false
    make_gif::Bool = false
    minR::Float64 = 1.0
    expand_time::Float64 = 1.0
    safety_margin::Float64 = 0.0   # [m] added around the vehicle footprint in every collision check during planning
    starting_index::Int64 = 0
    holo_cost::Matrix{Float64} = zeros(0, 0)   # obstacle-aware 2D cost-to-goal map (used when use_astar = true)
end

@with_kw mutable struct HybridAstarPlanner
    starting_node::HybridAstarNode = HybridAstarNode()
    nodes_collection::Dict{Int, HybridAstarNode} = Dict{Int, HybridAstarNode}()
    open_list::Array{HybridAstarNode} = Array{HybridAstarNode}[]
    closed_set::Set{Int} = Set{Int}()           # grid cells that have already been expanded
    loop_count::Int32 = 0
end


@with_kw mutable struct HybridAstarResult
    RSpath_final = Matrix{Any}[]
    hybrid_astar_states = Matrix{Any}[]
    actualpath = Matrix{Any}[]
    gears::Vector{Float64} = Float64[]          # driving direction (+1 forward, -1 reverse) at each column of actualpath
    planning_time::Float64 = 0.0
    tol_length::Float64 = 0.0
    x_interp::Any = Any
    y_interp::Any = Any
    ψ_interp::Any = Any
end


@with_kw mutable struct HybridAstarSearcher
    s::HybridAstarSettings = HybridAstarSettings()
    p::HybridAstarPlanner = HybridAstarPlanner()
    r::HybridAstarResult = HybridAstarResult()
end
