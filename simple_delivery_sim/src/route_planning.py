import networkx as nx
import osmnx as ox


def find_shortest_route(graph, point_a, point_b):
    """
    Finds the shortest route between two points on the graph.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        point_a (tuple): The (latitude, longitude) of the starting point.
        point_b (tuple): The (latitude, longitude) of the destination point.

    Returns:
        list: A list of nodes representing the shortest path.
    """
    try:
        # Find the nearest nodes to the given points
        node_a = ox.distance.nearest_nodes(graph, point_a[1], point_a[0])
        node_b = ox.distance.nearest_nodes(graph, point_b[1], point_b[0])

        # Find the shortest path between the nodes
        shortest_path = nx.shortest_path(graph, source=node_a, target=node_b, weight="length")
        return shortest_path
    except Exception as e:
        print(f"Error finding shortest route: {e}")
        return None


def find_shortest_route_visiting_all(graph, delivery_points, start_lat, start_lon):
    """
    Finds a heuristic shortest route that visits all delivery points.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        delivery_points (list): A list of (latitude, longitude) tuples representing delivery points.

    Returns:
        list: A list of nodes representing the route visiting all points.
    """
    try:
        # Find the nearest nodes for all delivery points
        nodes = [
            ox.distance.nearest_nodes(graph, point[1], point[0])
            for point in delivery_points
        ]

        # Start with the first node
        route = [ox.distance.nearest_nodes(graph, start_lon, start_lat)]

        # Greedy TSP heuristic: Visit the nearest unvisited node
        while nodes:
            current_node = route[-1]
            next_node = min(nodes, key=lambda node: nx.shortest_path_length(graph, current_node, node, weight="length"))
            route.append(next_node)
            nodes.remove(next_node)

        nodes.append(route[0])  # Return to the starting point

        return route
    except Exception as e:
        print(f"Error finding shortest route visiting all points: {e}")
        return None


def find_hub_and_spoke_routes(graph, delivery_points, start_lat, start_lon, stops_per_route=1):
    """
    Finds hub-and-spoke routes for delivery points.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        delivery_points (list): A list of (latitude, longitude) tuples representing delivery points.

    Returns:
        list: A list of routes for each delivery point.
    """
    try:
        # Find the nearest nodes for all delivery points
        nodes = [
            ox.distance.nearest_nodes(graph, point[1], point[0])
            for point in delivery_points
        ]

        print(f"Latitude: {start_lat}, Longitude: {start_lon}")
        # Start with the first node
        start_node = ox.distance.nearest_nodes(graph, start_lon, start_lat)

        # Create a route for each delivery point
        routes = []
        while nodes:
            route = [start_node]
            # Pick the nearest unvisited node
            while len(route) < stops_per_route+1 and nodes:
                current_node = route[-1]
                next_node = min(nodes, key=lambda node: nx.shortest_path_length(graph, current_node, node, weight="length"))
                route.append(next_node)
                nodes.remove(next_node)
            current_route = route + [start_node]  # Return to the starting point
            routes.append(current_route)

        return routes
    except Exception as e:
        print(f"Error finding hub-and-spoke routes: {e}")
        return None
