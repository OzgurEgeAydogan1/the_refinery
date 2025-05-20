import networkx as nx


def estimate_route_time(graph, route, max_speed=40, stop_time=60, verbose=False):
    """
    Estimates the total time required to complete a route.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        route (list): A list of nodes representing the route.
        max_speed (float): The maximum speed in km/h (default is 40 km/h).
        stop_time (float): The stopping time at each point in seconds (default is 60 seconds).

    Returns:
        float: The estimated total time in seconds.
    """
    total_time = 0  # Total time in seconds

    # Convert max_speed from km/h to m/s
    max_speed_mps = max_speed * 1000 / 3600

    for i in range(len(route) - 1):
        # Get the current and next node
        current_node = route[i]
        next_node = route[i + 1]

        # Calculate the shortest path distance between the nodes
        distance = nx.shortest_path_length(graph, source=current_node, target=next_node, weight="length")

        # Calculate travel time for this segment
        travel_time = distance / max_speed_mps
        total_time += travel_time
        if verbose:
            print(f"Travel time from {current_node} to {next_node}: {travel_time:.2f} seconds ({distance:.2f} m)")

        # Add stopping time at the current point
        total_time += stop_time

    # Add stopping time at the final point
    total_time += stop_time

    return total_time
