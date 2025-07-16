import os
import networkx as nx
import matplotlib.image as mpimg
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation

from .visualise_map import plot_background_image


def draw_vehicle_at_point(artist, ax, img, lat, lon, img_height, img_width, zorder=3):
    """
    Draws a frame of the vehicle at a specific point on the map.
    Args:
        artist (matplotlib.artist.Artist): The artist object to be drawn.
        ax (matplotlib.axes.Axes): The axes on which to plot the vehicle.
        png_path (str): Path to the PNG image of the vehicle.
        lat (float): Latitude of the point where the vehicle is located.
        lon (float): Longitude of the point where the vehicle is located.
    Returns:
        artist (matplotlib.artist.Artist): The artist object representing the vehicle.
    """
    left = lon - img_width / 2
    right = lon + img_width / 2
    bottom = lat - img_height / 2
    top = lat + img_height / 2
    if artist is not None:
        artist.set_extent([left, right, bottom, top])
        return artist
    return ax.imshow(img, extent=[left, right, bottom, top], zorder=zorder)


def draw_route_lines(graph, ax, prev_target, next_target, color='blue'):
    """
    Draws the route lines on the map.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        ax (matplotlib.axes.Axes): The axes on which to plot the route lines.
        prev_target (int): The previous target node index.
        next_target (int): The next target node index.
    Returns:
        artists (list): A list of artists representing the route lines.
    """
    artists = []
    route = nx.shortest_path(
        graph, source=prev_target, target=next_target, weight='length'
    )
    path_coords = [(graph.nodes[n]['y'], graph.nodes[n]['x']) for n in route]
    lines = ax.plot(
        [lon for lat, lon in path_coords],  # Longitude
        [lat for lat, lon in path_coords],  # Latitude
        color=color,
        linewidth=2,
        alpha=0.3
    )
    artists.extend(lines)
    # Draw arrows along the path
    for j in range(len(path_coords) - 1):
        start = path_coords[j]
        end = path_coords[j + 1]
        arrow = mpatches.FancyArrowPatch(
            (start[1], start[0]), (end[1], end[0]),
            arrowstyle='->', color=color, mutation_scale=10, linewidth=1, alpha=0.5
        )
        ax.add_patch(arrow)
        artists.append(arrow)
    return artists


def draw_targets(graph, ax, route, prev_idx, next_idx, zorder=2):
    """
    Draws the target nodes on the map.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        ax (matplotlib.axes.Axes): The axes on which to plot the target nodes.
        route (list): A list of node indices representing the route.
        prev_target (int): The last visited target node index.
        next_target (int): The next target node index.
        zorder (int): Z-order for the targets.
    Returns:
        artists (list): A list of artists representing the target nodes.
    """
    artists = []
    for i, node in enumerate(route):
        lat = graph.nodes[node]['y']
        lon = graph.nodes[node]['x']
        color = 'green' if i <= prev_idx else 'blue' if i == next_idx else 'red'
        circle = mpatches.Circle((lon, lat), radius=0.0001, color=color, zorder=zorder)
        ax.add_patch(circle)
        artists.append(circle)
    return artists


def draw_target_sets(graph, ax, not_visited, visited, target, zorder=2):
    """
    Draws the target sets on the map.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        ax (matplotlib.axes.Axes): The axes on which to plot the target sets.
        not_visited (list): List of node indices that have not been visited.
        visited (list): List of node indices that have been visited.
        target (list): List of target node indices.
        zorder (int): Z-order for the targets.
    Returns:
        artists (list): A list of artists representing the target sets.
    """
    artists = []

    def draw_node(node, color):
        lat = graph.nodes[node]['y']
        lon = graph.nodes[node]['x']
        circle = mpatches.Circle((lon, lat), radius=0.0001, color=color, zorder=zorder)
        ax.add_patch(circle)
        artists.append(circle)

    for node in not_visited:
        draw_node(node, 'red')
    for node in visited:
        draw_node(node, 'green')
    for node in target:
        draw_node(node, 'blue')
    return artists


def animate_tsp_route(graph, route, speed_kph, ax, sim_dt=20.0, img=None, img_height=0.001, img_width=0.001, fps=30., stop_duration=300.0):
    """
    Animates a TSP route on the map.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        route (list): A list of node indices representing the route.
        speed_kph (float): Speed of the vehicle in kilometers per hour.
        ax (matplotlib.axes.Axes): The axes on which to plot the vehicle.
        sim_dt (float): Time to step the simulation in seconds per second. Defaults to 20.0.
        img (numpy.ndarray): PNG image of the vehicle to be animated. Defaults to the Van
        img_height (float): Height of the vehicle image in degrees. (Relative to lat/lon)
        img_width (float): Width of the vehicle image in degrees. (Relative to lat/lon)
        fps (float): Frames per second for the animation. Defaults to 30.
        stop_duration (float): Duration to stop at each delivery in seconds. Defaults to 5.0.
    Returns:
        FuncAnimation: The animation object.
    """
    if img is None:
        img = load_van_png()

    speed_mps = speed_kph * 1000 / 3600  # Convert speed to meters per second

    plan, path = build_van_animation_plan(graph, route, speed_mps, stop_duration, fps, sim_dt)
    num_frames = len(plan)
    print(f"Starting animation with {num_frames} frames at {fps} fps.")

    plot_background_image(graph, ax)

    van_artist = None
    prev_artists = []
    last_frame = None

    timer_text = ax.text(
        0.99, 0.99, '', transform=ax.transAxes,
        ha='right', va='top', fontsize=14, color='black',
        bbox=dict(facecolor='white', alpha=0.7, edgecolor='none')
    )

    def update(frame):
        nonlocal van_artist, prev_artists, last_frame

        # Calculate simulated time (in seconds)
        sim_time_sec = frame * sim_dt / fps
        hours = int(sim_time_sec // 3600)
        minutes = int((sim_time_sec % 3600) // 60)
        seconds = int(sim_time_sec % 60)
        timer_text.set_text(f"Time: {hours:02d}:{minutes:02d}:{seconds:02d}")

        # Optimization: If this frame is a stop and the previous frame was also this stop, just return prev_artists
        route_idx, dist_traveled, lat, lon, _, _, _ = plan[frame]
        if frame > 0:
            prev_route_idx, prev_dist_traveled, _, _, _, _, _ = plan[frame - 1]
            if (route_idx == prev_route_idx) and (dist_traveled == prev_dist_traveled):
                return prev_artists

        # Remove previous artists (route lines, arrows, targets)
        for artist in prev_artists:
            try:
                if artist is not van_artist:
                    artist.remove()
            except Exception:
                pass

        van_artist = draw_vehicle_at_point(van_artist, ax, img, lat, lon, img_height, img_width)
        # Draw only the current segment and targets
        prev_target = route[max(0, min(len(route)-1, route_idx))]
        next_idx = min(len(route)-1, route_idx+1)
        next_target = route[next_idx]
        print(f"Updating frame {frame + 1}/{num_frames}: from {route_idx+1} to {next_idx+1} / {len(route)}")
        route_line_artists = draw_route_lines(graph, ax, prev_target, next_target)
        target_artists = draw_targets(graph, ax, route, route_idx, next_idx)
        artists = [van_artist] + route_line_artists + target_artists
        prev_artists = artists
        last_frame = frame

        return [timer_text] + artists

    ani = FuncAnimation(ax.figure, update, frames=num_frames, repeat=False, blit=False)
    return ani


def animate_hns_route(
    graph,
    ungrouped_robot_routes,
    num_robots,
    speed_kph,
    ax,
    sim_dt=20.0,
    img=None,
    img_height=0.0013,
    img_width=0.0005,
    fps=30.,
    stop_duration=30.0
):
    """
    Animates multiple hub-and-spoke robot routes on the map in parallel.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        ungrouped_robot_routes (list of list): Each sublist is a list of node indices for a robot's route.
        num_robots (int): Number of robots to animate.
        speed_kph (float): Speed of the robots in kilometers per hour.
        ax (matplotlib.axes.Axes): The axes on which to plot the robots.
        sim_dt (float): Time to step the simulation in seconds per second.
        img (numpy.ndarray): PNG image of the robot to be animated.
        img_height (float): Height of the robot image in degrees.
        img_width (float): Width of the robot image in degrees.
        fps (float): Frames per second for the animation.
        stop_duration (float): Duration to stop at each delivery in seconds.
    Returns:
        FuncAnimation: The animation object.
    """
    if img is None:
        img = load_robot_png()

    speed_mps = speed_kph * 1000 / 3600  # Convert speed to meters per second

    plans, paths, robot_routes = build_hub_and_spoke_animation_plans(
        graph, ungrouped_robot_routes, num_robots, speed_mps, stop_duration, fps, sim_dt
    )
    num_robots = len(plans)
    num_frames = max(len(plan) for plan in plans)
    print(f"Animating {num_robots} robots with {num_frames} frames at {fps} fps.")

    plot_background_image(graph, ax)

    robot_artists = [None] * num_robots
    prev_artists = [[] for _ in range(num_robots)]

    timer_text = ax.text(
        0.99, 0.99, '', transform=ax.transAxes,
        ha='right', va='top', fontsize=14, color='black',
        bbox=dict(facecolor='white', alpha=0.7, edgecolor='none')
    )

    def update(frame):
        nonlocal robot_artists, prev_artists
        artists = []
        for i in range(num_robots):
            plan = plans[i]
            # If this robot's plan is shorter, keep it at the last position
            if frame < len(plan):
                route_idx, dist_traveled, lat, lon, _, _, _ = plan[frame]
            else:
                artists.extend(prev_artists[i])
                continue
            # Optimization: If this frame is a stop and the previous frame was also this stop, just return prev_artists
            if frame > 0:
                prev_route_idx, prev_dist_traveled, _, _, _, _, _ = plan[frame - 1]
                if (route_idx == prev_route_idx) and (dist_traveled == prev_dist_traveled):
                    artists.extend(prev_artists[i])
                    continue
            # Remove previous artists for this robot
            for artist in prev_artists[i]:
                try:
                    if artist is not robot_artists[i]:
                        artist.remove()
                except Exception:
                    pass

            # Draw robot
            robot_artists[i] = draw_vehicle_at_point(robot_artists[i], ax, img, lat, lon, img_height, img_width)
            # Draw only the current segment and targets for this robot
            route = robot_routes[i]
            prev_target = route[max(0, min(len(route)-1, route_idx))]
            next_idx = min(len(route)-1, route_idx+1)
            next_target = route[next_idx]
            route_line_artists = draw_route_lines(graph, ax, prev_target, next_target, color='blue')
            target_artists = draw_targets(graph, ax, route, route_idx, next_idx)
            robot_frame_artists = [robot_artists[i]] + route_line_artists + target_artists
            prev_artists[i] = robot_frame_artists
            artists.extend(robot_frame_artists)
        if (frame + 1) % 10 == 0:
            print(f"Updating frame {frame + 1}/{num_frames}")

        # Calculate simulated time (in seconds)
        sim_time_sec = frame * sim_dt / fps
        hours = int(sim_time_sec // 3600)
        minutes = int((sim_time_sec % 3600) // 60)
        seconds = int(sim_time_sec % 60)
        timer_text.set_text(f"Time: {hours:02d}:{minutes:02d}:{seconds:02d}")

        return [timer_text] + artists

    ani = FuncAnimation(ax.figure, update, frames=num_frames, repeat=False, blit=False)
    return ani


def animate_hybrid_route(
    graph,
    van_route,
    robot_routes_per_stop,
    num_robots_per_van,
    van_speed_kph,
    robot_speed_kph,
    ax,
    van_stop_duration=300.0,
    robot_stop_duration=30.0,
    sim_dt=20.0,
    van_img=None,
    robot_img=None,
    van_img_height=0.001,
    van_img_width=0.001,
    robot_img_height=0.0013,
    robot_img_width=0.0005,
    fps=30.,
):
    if van_img is None:
        van_img = load_van_png()
    if robot_img is None:
        robot_img = load_robot_png()

    van_speed_mps = van_speed_kph * 1000 / 3600
    robot_speed_mps = robot_speed_kph * 1000 / 3600

    # Build van movement plan (excluding stops)
    base_van_plan, van_path = build_van_animation_plan(
        graph, van_route, van_speed_mps, 0, fps, sim_dt
    )

    # For each van stop (excluding depot), build robot animation plans
    robot_plans_per_stop = []
    robot_paths_per_stop = []
    max_robot_frames_per_stop = []
    for robot_routes in robot_routes_per_stop:
        if robot_routes:
            n_robots = min(len(robot_routes), num_robots_per_van)
            plans, paths, _ = build_hub_and_spoke_animation_plans(
                graph, robot_routes, n_robots, robot_speed_mps, robot_stop_duration, fps, sim_dt
            )
            max_robot_frames_per_stop.append(max(len(p) for p in plans))
        else:
            plans, paths = [], []
            max_robot_frames_per_stop.append(0)
        robot_plans_per_stop.append(plans)
        robot_paths_per_stop.append(paths)

    # Build the hybrid plan: for each van stop, add pre-wait, robot delivery, post-wait
    hybrid_van_plan = []
    hybrid_robot_plan_indices = []
    van_plan_idx = 0

    for stop_idx in range(len(van_route)):
        if stop_idx != 0:
            # Pre-wait
            pre_wait_frames = int((van_stop_duration / 2) * fps / sim_dt)
            for _ in range(pre_wait_frames):
                hybrid_van_plan.append(base_van_plan[van_plan_idx-1])
                hybrid_robot_plan_indices.append((stop_idx-1, -1))  # -1: robots not started yet

            # Robots deliver (robots for THIS stop_idx, i.e. current stop)
            robot_frames = max_robot_frames_per_stop[stop_idx-1]
            for robot_frame in range(robot_frames):
                hybrid_van_plan.append(base_van_plan[van_plan_idx-1])
                hybrid_robot_plan_indices.append((stop_idx-1, robot_frame))

            # Post-wait
            post_wait_frames = int((van_stop_duration / 2) * fps / sim_dt)
            for _ in range(post_wait_frames):
                hybrid_van_plan.append(base_van_plan[van_plan_idx-1])
                hybrid_robot_plan_indices.append((stop_idx-1, robot_frames))

        # Move van to the next stop
        while van_plan_idx < len(base_van_plan) and base_van_plan[van_plan_idx][0] == stop_idx:
            hybrid_van_plan.append(base_van_plan[van_plan_idx])
            hybrid_robot_plan_indices.append((None, None))
            van_plan_idx += 1

    # After last stop, continue van movement if any
    while van_plan_idx < len(base_van_plan):
        hybrid_van_plan.append(base_van_plan[van_plan_idx])
        hybrid_robot_plan_indices.append((None, None))
        van_plan_idx += 1

    num_frames = len(hybrid_van_plan)
    print(f"Hybrid animation: {num_frames} frames at {fps} fps.")

    plot_background_image(graph, ax)

    van_artist = None
    robot_artists = []
    prev_van_artists = []
    prev_robot_artists = []
    timer_text = ax.text(
        0.99, 0.99, '', transform=ax.transAxes,
        ha='right', va='top', fontsize=14, color='black',
        bbox=dict(facecolor='white', alpha=0.7, edgecolor='none')
    )

    visited = set()
    not_visited = set()
    target = set()

    for routes in robot_routes_per_stop:
        for route in routes:
            not_visited.update(route)

    def update(frame):
        nonlocal van_artist, robot_artists, prev_van_artists, prev_robot_artists

        # Timer
        sim_time_sec = frame * sim_dt / fps
        hours = int(sim_time_sec // 3600)
        minutes = int((sim_time_sec % 3600) // 60)
        seconds = int(sim_time_sec % 60)
        timer_text.set_text(f"Time: {hours:02d}:{minutes:02d}:{seconds:02d}")

        if (frame + 1) % 10 == 0:
            print(f"Updating frame {frame + 1}/{num_frames}")

        # Remove previous artists
        for artist in prev_van_artists:
            try:
                if artist is not van_artist:
                    artist.remove()
            except Exception:
                pass
        for artist in prev_robot_artists:
            try:
                # Also remove robots since they can disappear
                artist.remove()
            except Exception:
                pass
        prev_van_artists = []
        prev_robot_artists = []

        # VAN: Get van position for this frame
        van_route_idx, _, van_lat, van_lon, _, _, _ = hybrid_van_plan[frame]
        van_artist = draw_vehicle_at_point(van_artist, ax, van_img, van_lat, van_lon, van_img_height, van_img_width)
        prev_target = van_route[max(0, min(len(van_route)-1, van_route_idx))]
        next_idx = min(len(van_route)-1, van_route_idx+1)
        next_target = van_route[next_idx]
        van_route_line_artists = draw_route_lines(graph, ax, prev_target, next_target, color='blue')
        prev_van_artists = [van_artist] + van_route_line_artists

        # ROBOTS: Animate only if in robot delivery phase
        robot_artists = []
        stop_idx, robot_frame = hybrid_robot_plan_indices[frame]
        if stop_idx is not None and robot_frame >= 0:
            robot_plans = robot_plans_per_stop[stop_idx]
            robot_paths = robot_paths_per_stop[stop_idx]
            for r_idx, (plan, path) in enumerate(zip(robot_plans, robot_paths)):
                if robot_frame < len(plan):
                    route_idx, _, lat, lon, r_visited, r_target, r_not_visited = plan[robot_frame]
                    visited.update(r_visited)
                    not_visited.update(r_not_visited)
                    target.update(r_target)
                    target.discard(visited)
                    not_visited.discard(visited)
                    artist = draw_vehicle_at_point(None, ax, robot_img, lat, lon, robot_img_height, robot_img_width)
                    route = robot_routes_per_stop[stop_idx][r_idx]
                    prev_idx = max(0, min(len(route)-1, route_idx))
                    prev_target = route[prev_idx]
                    next_idx = min(len(route)-1, route_idx+1)
                    next_target = route[next_idx]
                    route_line_artists = draw_route_lines(graph, ax, prev_target, next_target, color='orange')
                    robot_artists.append([artist] + route_line_artists)
                else:
                    prev_node = path[-1]
                    if prev_node in target:
                        visited.add(prev_node)
                        target.discard(prev_node)
                    robot_artists.append([])
        target_artists = draw_target_sets(
            graph, ax, not_visited, visited, target, zorder=2
        )
        prev_robot_artists = [item for sublist in robot_artists for item in sublist] + target_artists

        return [timer_text] + prev_van_artists + prev_robot_artists + target_artists

    ani = FuncAnimation(ax.figure, update, frames=num_frames, repeat=False, blit=False)
    return ani


def load_van_png():
    """
    Loads a PNG image of a vehicle (van)
    Returns:
        img (numpy.ndarray): The loaded PNG image.
    """
    png_path = os.path.join(os.path.dirname(__file__), 'assets/van.png')
    if not os.path.exists(png_path):
        raise FileNotFoundError(f"PNG file not found at {png_path}")
    # Load the PNG image
    return mpimg.imread(png_path)


def load_robot_png():
    """
    Loads a PNG image of a robot
    Returns:
        img (numpy.ndarray): The loaded PNG image.
    """
    png_path = os.path.join(os.path.dirname(__file__), 'assets/robot.png')
    if not os.path.exists(png_path):
        raise FileNotFoundError(f"PNG file not found at {png_path}")
    # Load the PNG image
    return mpimg.imread(png_path)


def build_van_animation_plan(graph, route, speed_mps, stop_duration, fps, sim_dt):
    """
    Builds the animation plan for the route, including stop frames at each delivery.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        route (list): A list of node indices representing the route.
        speed_mps (float): Speed of the vehicle in meters per second.
        stop_duration (float): Duration to stop at each delivery in seconds.
        fps (float): Frames per second for the animation.
        sim_dt (float): Time to step the simulation in seconds.
    Returns a list of (node_idx, dist_traveled, van lat, lon, visited, target, not_visited) for each frame, including stop frames at each delivery.
    """
    # Set of delivery nodes for quick lookup
    visited = set()
    not_visited = set(route)  # Initially all nodes are not visited
    target = set()  # Nodes that are currently targets for delivery
    visited.add(route[0])  # Mark the start node as visited
    not_visited.discard(route[0])  # Remove start node from not visited

    if route[0] != route[-1]:
        # Ensure the route starts and ends at the same node
        route = route + [route[0]]

    # Build the animation plan
    plan = []
    total_dist = 0.0
    path = [route[0]]
    dt = sim_dt / fps
    stop_frames = int(stop_duration * fps / sim_dt)
    for route_idx, node in enumerate(route[:-1]):
        # Always add stop frames at delivery nodes (except the very first, which is the start)
        if node not in visited and node in target:
            visited.add(node)
            target.discard(node)
            lat, lon = graph.nodes[node]['y'], graph.nodes[node]['x']
            for _ in range(stop_frames):
                plan.append((route_idx, total_dist, lat, lon, visited, target, not_visited))

        # Move to next node
        next_node = route[route_idx + 1]
        if next_node in not_visited:
            target.add(next_node)
            not_visited.discard(next_node)
        next_path = nx.shortest_path(graph, source=node, target=next_node, weight='length')
        path += next_path[1:]
        seg_dist = 0
        time_extra = 0
        for i in range(len(next_path)-1):
            dist = nx.shortest_path_length(graph, source=next_path[i], target=next_path[i+1], weight='length')
            seg_dist += dist
            lats = (graph.nodes[next_path[i]]['y'], graph.nodes[next_path[i+1]]['y'])
            lons = (graph.nodes[next_path[i]]['x'], graph.nodes[next_path[i+1]]['x'])
            time = time_extra + dist / speed_mps if speed_mps > 0 else 0
            frames = max(1, int(time / dt))
            time_extra = time - frames * dt
            for f in range(frames):
                frac = f / frames
                interp_dist = total_dist + frac * seg_dist
                lat = (1 - frac) * lats[0] + frac * lats[1]
                lon = (1 - frac) * lons[0] + frac * lons[1]
                plan.append((route_idx, interp_dist, lat, lon, visited, target, not_visited))
        total_dist += seg_dist
    # Add stop frames at the final node
    if route[-1] not in visited:
        lat, lon = graph.nodes[route[-1]]['y'], graph.nodes[route[-1]]['x']
        for _ in range(stop_frames):
            plan.append((len(route)-1, dist, lat, lon, visited, target, not_visited))
    return plan, path


def build_hub_and_spoke_animation_plans(graph, robot_routes, n_robots, speed_mps, stop_duration, fps, sim_dt):
    """
    Builds animation plans for multiple robots.
    Args:
        graph: networkx.MultiDiGraph
        robot_routes: list of list of node indices
        n_robots: int
        speed_mps: float
        stop_duration: float
        fps: float
        sim_dt: float
    Returns:
        plans: list of lists (each is a robot's animation plan)
        paths: list of lists (each is a robot's full path)
    """
    plans = []
    paths = []
    # Calculate the total time for each route
    total_distances = [
        sum(nx.shortest_path_length(graph, source=route[i], target=route[i+1], weight='length') for i in range(len(route)-1))
        / speed_mps + (len(route) - 1) * stop_duration
        for route in robot_routes
    ]
    # First sort the paths by distance to ensure robots travel similar distances
    sorted_routes_n_distances = zip(robot_routes, total_distances)
    sorted_routes_n_distances = [(route, dist) for (route, dist) in sorted(sorted_routes_n_distances, key=lambda x: x[1], reverse=True)]

    # Now organise the routes into N groups of roughly equal length where N is the number of robots
    grouped_routes = [[] for _ in range(n_robots)]
    route_lens = [0.] * n_robots
    while len(sorted_routes_n_distances):
        idx = min(range(n_robots), key=lambda i: route_lens[i])
        route, dist = sorted_routes_n_distances.pop(0)
        grouped_routes[idx].extend(route)
        route_lens[idx] += dist

    for route in grouped_routes:
        plan, path = build_van_animation_plan(graph, route, speed_mps, stop_duration, fps, sim_dt)
        plans.append(plan)
        paths.append(path)
    return plans, paths, grouped_routes
