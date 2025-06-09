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


def step_animation_route(graph, route, img, img_height, img_width, speed_mps, dist_traveled, dt, ax=None, artist=None):
    """
    Creates a step in the animation for the vehicle moving along the route.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        route (list): A list of node indices representing the route.
        img (numpy.ndarray): The PNG image of the vehicle.
        img_height (float): Height of the vehicle image in degrees.
        img_width (float): Width of the vehicle image in degrees.
        speed_mps (float): Speed of the vehicle in meters per second.
        dist_traveled (float): Distance traveled by the vehicle in meters on the current route.
        dt (float): Time to step the simulation in seconds.
        ax (matplotlib.axes.Axes): The axes on which to plot the vehicle. If None, nothing is plotted.
        artist (matplotlib.artist.Artist): The artist object to be drawn. If None, a new artist is created.
    Returns:
        dist_traveled (float): Updated distance traveled by the vehicle in meters.
        overshoot (float): Amount of overshoot if the vehicle has reached the end of the route (m). None if not at the end.
        artist (matplotlib.artist.Artist): The artist object representing the vehicle at the new position.
    """
    dist_traveled += speed_mps * dt
    route_length = 0
    # Make sure the path has the full route
    path = [route[0]]
    for i, node in enumerate(route[1:], start=1):
        path += nx.shortest_path(
            graph, source=path[-1], target=node, weight='length'
        )

    pos = None
    prev_idx = -1
    next_idx = -1
    for i, node in enumerate(path[1:], start=0):
        prev_node = path[i]
        dist = nx.shortest_path_length(
            graph, prev_node, node, weight='length'
        )
        if pos is None:
            if node in route:
                idx = route.index(node)
                # Once we've visited a node, we don't need to visit it again
                if idx > prev_idx:
                    prev_idx = idx
                    next_idx = idx + 1 if idx + 1 < len(route) else idx 
            if route_length < dist_traveled <= route_length + dist:
                lat = graph.nodes[node]['y'] - graph.nodes[prev_node]['y']
                lon = graph.nodes[node]['x'] - graph.nodes[prev_node]['x']
                pc = (dist_traveled - route_length) / dist
                lat = lat * pc + graph.nodes[prev_node]['y']
                lon = lon * pc + graph.nodes[prev_node]['x']
                pos = (lat, lon)
        route_length += dist

    if pos is not None:
        lat, lon = pos
        if ax is not None:
            vehicle_artist = draw_vehicle_at_point(artist, ax, img, lat, lon, img_height, img_width)
            return dist_traveled, None, (prev_idx, next_idx), vehicle_artist
        return dist_traveled, None, (prev_idx, next_idx), None
    else:
        return dist_traveled, dist_traveled - route_length, (prev_idx, next_idx), None


def animate_tsp_route(graph, route, speed_kph, ax, sim_dt=20.0, img=None, img_height=0.001, img_width=0.001, fps=30.):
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
    Returns:
        FuncAnimation: The animation object.
    """
    if img is None:
        img = load_van_png()

    dt = sim_dt / fps

    speed_mps = speed_kph * 1000 / 3600  # Convert speed to meters per second
    dist_traveled = 0.0

    # Calculate how many frames we need to animate
    overshoot = None
    num_frames = 0
    while overshoot is None:
        dist_traveled, overshoot, _, _ = step_animation_route(
            graph, route, img, img_height, img_width, speed_mps=speed_mps, dist_traveled=dist_traveled, dt=dt)
        num_frames += 1

    print(f"Starting animation with {num_frames} frames at {fps} fps.")

    plot_background_image(graph, ax)

    van_artist = None
    prev_artists = []

    def update(frame):
        nonlocal dist_traveled
        nonlocal van_artist
        nonlocal prev_artists
        print(f"Updating frame {frame + 1}/{num_frames}...")

        for artist in prev_artists:
            try:
                if artist is not van_artist:
                    artist.remove()
            except Exception:
                pass

        overshoot = 0
        dist_traveled, overshoot, (prev_idx, next_idx), van_artist = step_animation_route(
            graph, route, img, img_height, img_width, ax=ax, speed_mps=speed_mps, dist_traveled=dist_traveled, dt=dt, artist=van_artist)
        prev_target = route[prev_idx]
        next_target = route[next_idx]
        route_line_artists = draw_route_lines(graph, ax, prev_target, next_target)
        target_artists = draw_targets(graph, ax, route, prev_idx, next_idx)
        artists = [van_artist] + route_line_artists + target_artists
        if artists is None:
            print("No artists to draw, skipping frame.")
            artists = []
        prev_artists = artists
        if overshoot is not None:
            dist_traveled = overshoot
            return artists
        return artists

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
