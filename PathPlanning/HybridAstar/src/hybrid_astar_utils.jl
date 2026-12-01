include("types.jl")
include("setup.jl")
include("../../ReedsSheppsCurves/src/ReedsSheppsUtils.jl")
include("../../CollisionDetection/src/utils.jl")


function plotRes(hybrid_astar::HybridAstarSearcher)
    title_string = "Iterations: $(hybrid_astar.p.loop_count), Expansions: $(length(hybrid_astar.p.nodes_collection)), Open List: $(size(hybrid_astar.p.open_list, 1))"
    h = plot(size = [600, 600], title = title_string, xlim=(hybrid_astar.s.stbound[1, 1]-2, hybrid_astar.s.stbound[1, 2]+2), ylim=(hybrid_astar.s.stbound[2, 1]-2, hybrid_astar.s.stbound[2, 2]+2))
    h = PlotWall(h, Block2Pts(hybrid_astar.s.obstacle_list))

    if length(hybrid_astar.p.nodes_collection) > 1
        for (key, node) in hybrid_astar.p.nodes_collection
            cur_st = node.states
            arrowsize = 0.05
            quiver!(h, [cur_st[1]], [cur_st[2]], quiver = ([arrowsize*cos(cur_st[3])], [arrowsize*sin(cur_st[3])]),color =:gray, legend = false)
        end
    end

    if size(hybrid_astar.r.actualpath, 1) >= 1
        h = plot!(h, hybrid_astar.r.actualpath[1,:], hybrid_astar.r.actualpath[2,:], color =:green, linewidth = 5)
    end

    cur_st = hybrid_astar.s.starting_states
    arrowsize = 0.1
    quiver!(h, [cur_st[1]], [cur_st[2]], quiver = ([arrowsize*cos(cur_st[3])], [arrowsize*sin(cur_st[3])]),color =:red, legend = false, linewidth = 5)

    cur_st = hybrid_astar.s.ending_states
    arrowsize = 0.1
    quiver!(h, [cur_st[1]], [cur_st[2]], quiver = ([arrowsize*cos(cur_st[3])], [arrowsize*sin(cur_st[3])]),color =:green, legend = false, linewidth = 5)

    xlabel!("X [m]")
    ylabel!("Y [m]")
    return h
end

function plotPlannerPath(hybrid_astar::HybridAstarSearcher)
    title_string = "Iterations: $(hybrid_astar.p.loop_count), Expansions: $(length(hybrid_astar.p.nodes_collection)), Open List: $(size(hybrid_astar.p.open_list, 1))"
    h = plot(size = [600, 600], title = title_string, xlim=(hybrid_astar.s.stbound[1, 1]-2, hybrid_astar.s.stbound[1, 2]+2), ylim=(hybrid_astar.s.stbound[2, 1]-2, hybrid_astar.s.stbound[2, 2]+2))
    h = PlotWall(h, Block2Pts(hybrid_astar.s.obstacle_list))

    h = plot!(h, hybrid_astar.r.actualpath[1,:], hybrid_astar.r.actualpath[2,:], color =:green, linewidth = 5, alpha = 0.2)
    cur_st = hybrid_astar.s.starting_states
    arrowsize = 0.1
    quiver!(h, [cur_st[1]], [cur_st[2]], quiver = ([arrowsize*cos(cur_st[3])], [arrowsize*sin(cur_st[3])]),color =:red, legend = false, linewidth = 5)

    cur_st = hybrid_astar.s.ending_states
    arrowsize = 0.1
    quiver!(h, [cur_st[1]], [cur_st[2]], quiver = ([arrowsize*cos(cur_st[3])], [arrowsize*sin(cur_st[3])]),color =:green, legend = false, linewidth = 5)

    xlabel!("X [m]")
    ylabel!("Y [m]")
    return h
end

function getVehAnim(hybrid_astar::HybridAstarSearcher)
    anim = Plots.Animation()
    title_string = "Parking Replay"
    h = plot(size = [600, 600], title = title_string, xlim=(hybrid_astar.s.stbound[1, 1]-2, hybrid_astar.s.stbound[1, 2]+2), ylim=(hybrid_astar.s.stbound[2, 1]-2, hybrid_astar.s.stbound[2, 2]+2))
    h = PlotWall(h, Block2Pts(hybrid_astar.s.obstacle_list))
    if size(hybrid_astar.r.actualpath, 1) >= 1
        x_interp = hybrid_astar.r.x_interp
        y_interp = hybrid_astar.r.y_interp
        ψ_interp = hybrid_astar.r.ψ_interp
        steps = 50
        traver_s_list = LinRange(0, hybrid_astar.r.tol_length, steps)
        for i in 1:1:size(traver_s_list, 1)-1
            traver_s = traver_s_list[i]
            traver_s_next = traver_s_list[i+1]
            travel_list = LinRange(traver_s, traver_s_next, 2)
            h = plot!(h, x_interp(travel_list), y_interp(travel_list), color =:green, linewidth = 5)
            veh_block = [x_interp(travel_list[end]) + hybrid_astar.s.vehicle_size[1]/2*cos(ψ_interp(travel_list[end])), y_interp(travel_list[end])+ hybrid_astar.s.vehicle_size[1]/2*sin(ψ_interp(travel_list[end])), ψ_interp(travel_list[end]), hybrid_astar.s.vehicle_size[1]/2,  hybrid_astar.s.vehicle_size[2]/2]
            veh_pts = GetRectanglePts(veh_block)
            h = PlotVehicle(h, veh_pts)
            if hybrid_astar.s.draw_fig
                display(h)
                sleep(0.1)
            end
            Plots.frame(anim)
        end
        gif(anim, "./gifholder/VehAnim.gif", fps = Int32(ceil(1/(hybrid_astar.r.tol_length/steps/1))))
    else
        println("No solution!!")
        return nothing
    end
end


function retrievePath(hybrid_astar::HybridAstarSearcher, goal_node::HybridAstarNode, RSgears)
    # Rebuild the path from the motion primitives that were actually expanded (and collision-checked)
    # during the search, followed by the Reeds-Shepp connection to the goal.
    nodes = hybrid_astar.p.nodes_collection
    chain = [goal_node]
    while chain[end].parent !== nothing
        push!(chain, nodes[chain[end].parent])
    end
    chain = chain[end:-1:1]                         # start -> node connected to the goal
    hybrid_astar.r.hybrid_astar_states = reduce(hcat, [node.states for node in chain])

    path = reshape(copy(chain[1].states), 3, 1)
    gears = Float64[]
    for k in 2:length(chain)
        node = chain[k]
        seg = transform(chain[k-1].states, hybrid_astar.s.paths_candi[:, :, node.prim])   # ends exactly at node.states
        gear = hybrid_astar.s.gear_set[(node.prim - 1) ÷ hybrid_astar.s.num_steer + 1]
        path = [path seg]
        append!(gears, fill(gear, size(seg, 2)))
    end
    RSpath = hybrid_astar.r.RSpath_final            # its first column is the last node's state
    path = [path RSpath[:, 2:end]]
    append!(gears, RSgears[2:end])
    gears = [isempty(gears) ? 1.0 : gears[1]; gears]   # one gear per column of path

    # remove repeated points (zero-length steps) so that arc length is strictly increasing
    ds = vec(sqrt.(sum(diff(path[1:2, :], dims = 2).^2, dims = 1)))
    keep = [true; ds .> 1e-9]
    path = path[:, keep]
    gears = gears[keep]

    # make the heading continuous (no ±2π jumps) so that it can be interpolated
    for i in 2:size(path, 2)
        path[3, i] = path[3, i-1] + modπ(path[3, i] - path[3, i-1])
    end
    hybrid_astar.r.actualpath = path
    hybrid_astar.r.gears = gears

    ds = vec(sqrt.(sum(diff(path[1:2, :], dims = 2).^2, dims = 1)))
    path_length = [0.0; cumsum(ds)]
    hybrid_astar.r.x_interp = linear_interpolation(path_length, path[1, :])
    hybrid_astar.r.y_interp = linear_interpolation(path_length, path[2, :])
    hybrid_astar.r.ψ_interp = linear_interpolation(path_length, path[3, :])
    hybrid_astar.r.tol_length = path_length[end]
end


function block_collision_check(hybrid_astar::HybridAstarSearcher, path, block_list)
    # true means collision-free. Checks every sparsity_num-th pose along the path, plus the last one.
    sparsity_num = 5
    n = size(path, 2)
    idx = n <= sparsity_num ? collect(1:n) : unique([collect(1:sparsity_num:n); n])
    x = path[1, idx]
    y = path[2, idx]
    ψ = path[3, idx]

    # (x, y) is the rear axle, so the vehicle rectangle's center is half a vehicle length ahead of it.
    # The rectangle is enlarged by safety_margin on every side, so that the path keeps a distance from the
    # obstacles that leaves room for tracking errors.
    m = hybrid_astar.s.safety_margin
    veh_his = [[x[i] + hybrid_astar.s.vehicle_size[1]/2*cos(ψ[i]), y[i]+ hybrid_astar.s.vehicle_size[1]/2*sin(ψ[i]), modπ(ψ[i]), hybrid_astar.s.vehicle_size[1]/2 + m, hybrid_astar.s.vehicle_size[2]/2 + m] for i in eachindex(x)]
    wall_pts = Block2Pts(block_list) # 2x5xNobs
    veh_pts = Block2Pts(veh_his)
    for i in 1:size(wall_pts, 3)
        for j in 1:size(veh_pts, 3)
            if !ConvexCollision(wall_pts[:,:,i], veh_pts[:,:,j])
                return false
            end
        end
    end
    return true
end

function circleShape(h,k,r)
    θ = LinRange(0, 2*π, 500)
    h.+r*sin.(θ), k.+r*cos.(θ)
end

function regulate_states(hybrid_astar::HybridAstarSearcher, states)
    # snaps a state to the nearest grid point (used for the grid bounds)
    st_reso = hybrid_astar.s.resolutions
    x_res = st_reso[1]
    y_res = st_reso[2]
    ψ_res = st_reso[3]

    x = round(states[1]/x_res)*x_res
    y = round(states[2]/y_res)*y_res
    ψ_ori = modπ(states[3])
    ψ = round(ψ_ori/ψ_res)*ψ_res
    return [x,y,ψ]
end

function RS_connected(hybrid_astar::HybridAstarSearcher, current_node::HybridAstarNode)
    cur_st = current_node.states
    goal_st = hybrid_astar.s.ending_states
    minR = hybrid_astar.s.minR
    block_list = hybrid_astar.s.obstacle_list
    norm_states = changeBasis(cur_st, goal_st, minR)
    opt_cmd, opt_cost, _, _ = allpath(norm_states)
    path, gears = createActPath(cur_st, minR, opt_cmd; return_gear = true)
    return block_collision_check( hybrid_astar, path, block_list), path, gears
end

function planHybridAstar!(hybrid_astar::HybridAstarSearcher)
    t1 = time()
    push!(hybrid_astar.p.open_list, hybrid_astar.p.starting_node)

    if hybrid_astar.s.make_gif anim = Plots.Animation() end
    while !isempty(hybrid_astar.p.open_list)
        hybrid_astar.p.loop_count = hybrid_astar.p.loop_count + 1

        sort!(hybrid_astar.p.open_list)
        current_node = popfirst!(hybrid_astar.p.open_list)
        termi_flag, final_path, final_gears = RS_connected(hybrid_astar, current_node)

        if (hybrid_astar.s.draw_fig || hybrid_astar.s.make_gif) && mod(hybrid_astar.p.loop_count, 10)==1
            h = plotRes(hybrid_astar)
            if hybrid_astar.s.draw_fig
                display(h)
                sleep(0.001)
            end

            if hybrid_astar.s.make_gif
                Plots.frame(anim)
            end
        end

        if termi_flag
            println("end code")
            hybrid_astar.r.RSpath_final  = final_path
            retrievePath(hybrid_astar, current_node, final_gears)
            @goto escape_label
        end

        FindNewNode(hybrid_astar, current_node)
    end

    @label escape_label

    if (hybrid_astar.s.draw_fig || hybrid_astar.s.make_gif)
        h = plotRes(hybrid_astar)
        if hybrid_astar.s.draw_fig
            display(h)
            sleep(0.1)
        end
        if hybrid_astar.s.make_gif
            Plots.frame(anim)
        end
    end
    if hybrid_astar.s.make_gif
        gif(anim, "./gifholder/HybridAstar.gif", fps = 2)
        getVehAnim(hybrid_astar)
    end

    t2 = time()
    hybrid_astar.r.planning_time = t2 - t1
    return nothing
end

function InOpen(hybrid_astar::HybridAstarSearcher, current_node::HybridAstarNode)
    for node in hybrid_astar.p.open_list
        if current_node.index == node.index
            return true
        end
    end
    return false
end

function InClose(hybrid_astar::HybridAstarSearcher, current_node::HybridAstarNode)
    return current_node.index in hybrid_astar.p.closed_set
end

function Encode(hybrid_astar::HybridAstarSearcher, states)
    # Index of the grid cell that contains the (continuous) state; 0 if it is outside the map.
    # The grid is only used to detect duplicate states; the node keeps the exact state.
    if !check_bounds(hybrid_astar, states)
        return Int64(0)
    end
    states_bounds = hybrid_astar.s.stbound
    resolutions = hybrid_astar.s.resolutions

    x_range = states_bounds[1,:]
    y_range = states_bounds[2,:]

    x_res = resolutions[1]
    y_res = resolutions[2]
    ψ_res = resolutions[3]

    x_id = round(Int, (states[1] - x_range[1])/x_res) + 1
    y_id = round(Int, (states[2] - y_range[1])/y_res) + 1
    y_num = round(Int, (y_range[2] - y_range[1])/y_res) + 1

    # heading wraps around: ψ = -π and ψ = π are the same heading and must share a cell
    ψ_num = round(Int, 2*pi/ψ_res)
    ψ_id = mod(round(Int, (modπ(states[3]) + pi)/ψ_res), ψ_num) + 1

    return Int64((x_id - 1)*y_num*ψ_num + (y_id - 1)*ψ_num + ψ_id)
end

function dg_cost(hybrid_astar::HybridAstarSearcher,  path)
    #### add obs collision
    block_list = hybrid_astar.s.obstacle_list
    if !block_collision_check(hybrid_astar, path, block_list)
        return Inf
    end
    return hybrid_astar.s.expand_time
end

function rs_heuristic(hybrid_astar::HybridAstarSearcher,   cur_st)
    goal_st = hybrid_astar.s.ending_states
    minR = hybrid_astar.s.minR
    # Option 1
    norm_states = changeBasis(cur_st, goal_st, minR)
    _, opt_cost, _, _ = allpath(norm_states)
    cost = opt_cost*minR

    # Option 2
    # cost = sqrt((cur_st[1]- goal_st[1])^2 + (cur_st[2]- goal_st[2])^2 + (cur_st[3]- goal_st[3])^2)
    # cost = sqrt((cur_st[1]- goal_st[1])^2 + (cur_st[2]- goal_st[2])^2)
    return cost
end

################################ Obstacle-aware holonomic heuristic ################################
# Shortest 2D path length from (x, y) to the goal around the obstacles, ignoring the vehicle's
# heading and turning radius. It is computed ONCE for the whole map (Dijkstra from the goal on an
# 8-connected grid with the x-y resolution) and then only looked up for each node.

function point_in_block(pt, block)
    # block = [x, y, ψ, half length, half width]
    dx = pt[1] - block[1]
    dy = pt[2] - block[2]
    c = cos(block[3]); s = sin(block[3])
    lx =  c*dx + s*dy
    ly = -s*dx + c*dy
    return abs(lx) <= block[4] && abs(ly) <= block[5]
end

function holonomic_cost_map(hybrid_astar::HybridAstarSearcher)
    xmin, xmax = hybrid_astar.s.stbound[1, 1], hybrid_astar.s.stbound[1, 2]
    ymin, ymax = hybrid_astar.s.stbound[2, 1], hybrid_astar.s.stbound[2, 2]
    rx, ry = hybrid_astar.s.resolutions[1], hybrid_astar.s.resolutions[2]
    nx = round(Int, (xmax - xmin)/rx) + 1
    ny = round(Int, (ymax - ymin)/ry) + 1
    blocked = [any(point_in_block([xmin + (i-1)*rx, ymin + (j-1)*ry], b) for b in hybrid_astar.s.obstacle_list) for i in 1:nx, j in 1:ny]

    D = fill(Inf, nx, ny)
    goal = hybrid_astar.s.ending_states
    gi = round(Int, (goal[1] - xmin)/rx) + 1
    gj = round(Int, (goal[2] - ymin)/ry) + 1
    if !(1 <= gi <= nx && 1 <= gj <= ny) || blocked[gi, gj]
        println("Goal cell is outside the map or blocked; the holonomic heuristic is disabled")
        return zeros(0, 0)
    end
    D[gi, gj] = 0.0
    done = falses(nx, ny)
    moves = [(di, dj) for di in -1:1 for dj in -1:1 if (di, dj) != (0, 0)]   # all 8 neighbors
    while true
        # pick the unfinished cell with the smallest cost (the map is small, so a linear scan is fine)
        best = Inf; bi = 0; bj = 0
        for i in 1:nx, j in 1:ny
            if !done[i, j] && D[i, j] < best
                best = D[i, j]; bi = i; bj = j
            end
        end
        bi == 0 && break
        done[bi, bj] = true
        for (di, dj) in moves
            i = bi + di; j = bj + dj
            if 1 <= i <= nx && 1 <= j <= ny && !blocked[i, j] && !done[i, j]
                D[i, j] = min(D[i, j], best + sqrt((di*rx)^2 + (dj*ry)^2))
            end
        end
    end
    return D
end

function astar_heuristic(hybrid_astar::HybridAstarSearcher,   cur_st)
    # Obstacle-aware holonomic heuristic (looked up from the precomputed map)
    D = hybrid_astar.s.holo_cost
    if !hybrid_astar.s.use_astar || isempty(D)
        return 0.0
    end
    rx, ry = hybrid_astar.s.resolutions[1], hybrid_astar.s.resolutions[2]
    i = round(Int, (cur_st[1] - hybrid_astar.s.stbound[1, 1])/rx) + 1
    j = round(Int, (cur_st[2] - hybrid_astar.s.stbound[2, 1])/ry) + 1
    i = clamp(i, 1, size(D, 1)); j = clamp(j, 1, size(D, 2))
    d = D[i, j]
    isinf(d) && return 0.0
    # Keep it from overestimating the true distance: an 8-connected grid path can be up to
    # 1/cos(22.5°) ≈ 1.082 times longer than the straight line, and the node and the goal can each
    # be up to half a cell diagonal away from their cell centers.
    return max(0.0, d*cos(pi/8) - sqrt(rx^2 + ry^2))
end



function FindNewNode(hybrid_astar::HybridAstarSearcher, current_node::HybridAstarNode)
    cur_idx = current_node.index
    cur_st = current_node.states
    push!(hybrid_astar.p.closed_set, cur_idx)

    neighbors_st = transform(cur_st, hybrid_astar.s.states_candi)
    neighbors_path = transform(cur_st, hybrid_astar.s.paths_candi)

    for prim in 1:hybrid_astar.s.num_neighbors
        # Continuous end state of the motion primitive. It is NOT snapped to the grid: the grid cell
        # (neighbor_idx) is only used to detect states that have already been reached.
        nb_st = neighbors_st[:, prim]
        nb_st[3] = modπ(nb_st[3])
        nb_path = neighbors_path[:,:,prim] # 3 x N [x;y;ψ]

        neighbor_idx = Encode(hybrid_astar, nb_st)
        if neighbor_idx == 0                                  # outside the map
            continue
        end
        if neighbor_idx in hybrid_astar.p.closed_set          # cell already expanded
            continue
        end

        travelcost = dg_cost(hybrid_astar, nb_path)
        if travelcost == Inf                                  # primitive collides
            continue
        end

        temp_g = current_node.g + travelcost

        if haskey(hybrid_astar.p.nodes_collection, neighbor_idx)
            # The cell is already in the open list: keep whichever state reaches it more cheaply
            temp_node = hybrid_astar.p.nodes_collection[neighbor_idx]
            if temp_g < temp_node.g
                temp_h = max(rs_heuristic(hybrid_astar, nb_st), astar_heuristic(hybrid_astar, nb_st))
                temp_node.states = nb_st
                temp_node.g = temp_g
                temp_node.h = temp_h
                temp_node.f = temp_g + temp_h
                temp_node.parent = cur_idx
                temp_node.prim = prim
            end
        else
            temp_h = max(rs_heuristic(hybrid_astar, nb_st), astar_heuristic(hybrid_astar, nb_st))
            temp_node = HybridAstarNode(parent = cur_idx, states = nb_st, index = neighbor_idx, g = temp_g, h = temp_h, f = temp_g + temp_h, prim = prim)
            hybrid_astar.p.nodes_collection[neighbor_idx] = temp_node
            push!(hybrid_astar.p.open_list, temp_node)
        end
    end
end

function check_bounds(hybrid_astar::HybridAstarSearcher, states)
    states_bounds = hybrid_astar.s.stbound
    for i in 1:2
        if states[i] < states_bounds[i,1] || states[i] > states_bounds[i,2]
            return false
        end
    end
    return true
end

function transform(init_st, states)
    res_states = zeros(size(states))
    θ = init_st[3]
    x = init_st[1]
    y = init_st[2]
    if size(states, 3) == 1
        if size(states, 2) == 1
            res_states[1] = states[1]*cos(θ) - states[2]*sin(θ) + x
            res_states[2] = states[1]*sin(θ) + states[2]*cos(θ) + y
            res_states[3] = states[3] + θ
        else
            res_states[1,:] = states[1,:]*cos(θ) .- states[2,:]*sin(θ) .+ x
            res_states[2,:] = states[1,:]*sin(θ) .+ states[2,:]*cos(θ) .+ y
            res_states[3,:] = states[3,:] .+ θ
        end
    else
        res_states[1,:,:] = states[1,:,:]*cos(θ) .- states[2,:,:]*sin(θ) .+ x
        res_states[2,:,:] = states[1,:,:]*sin(θ) .+ states[2,:,:]*cos(θ) .+ y
        res_states[3,:,:] = states[3,:,:] .+ θ
    end

    return res_states
end

function neighbor_origin(T, steer_set, gear_set) #init at [0,0,0] x,y,ψ
    # Motion primitives: drive an arc length T with each (gear, curvature) pair, starting at the origin.
    # paths_candi[:, i, k] is the pose after i steps of primitive k; states_candi[:, k] is its end pose.
    Δs = 1e-2
    num_col = round(Int, T/Δs)
    num_steer = size(steer_set, 1)
    num_gear = size(gear_set, 1)
    states_candi = zeros(3, num_steer*num_gear)
    paths_candi = zeros(3, num_col, num_steer*num_gear)
    for gear_idx in 1:num_gear
        for steer_idx in 1:num_steer
            states = [0.0, 0.0, 0.0]
            for i = 1:num_col
                states = arc_step(states, gear_set[gear_idx], steer_set[steer_idx], Δs)   # exact arc
                paths_candi[:,i,(gear_idx-1)*num_steer+steer_idx] = states
            end
            states_candi[:,(gear_idx-1)*num_steer+steer_idx] = states
        end
    end
    return states_candi, paths_candi
end
