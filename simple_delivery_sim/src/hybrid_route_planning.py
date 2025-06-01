import networkx as nx
import osmnx as ox

import numpy as np
from kmedoids import KMedoids
from src.route_planning import find_shortest_route_visiting_all, find_hub_and_spoke_routes

import optuna
# Reduce spam
optuna.logging.set_verbosity(optuna.logging.WARNING)


def find_best_hybrid_route(graph, delivery_points, start_lat, start_lon, max_distance=50, num_robots=4, packages_per_robot=1):
    """
    Plans a hybrid route that combines the van and robot routes.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        points (list): A list of (latitude, longitude) tuples representing delivery points.
        max_distance (float): The maximum radius (meters) robots will travel from the van.
        num_robots (int): The number of robots to use for delivery.
        packages_per_robot (int): The number of packages each robot can carry.
    Returns:
        tuple: A tuple containing the TSP route for the van and a list of robot routes.
        Note: The van TSP includes the starting point, and thus is 1 longer than the number of robot route groups.
    """
    centers, groups = perform_group_clustering(
        graph, delivery_points,
        max_group_size=num_robots * packages_per_robot,
        max_distance=max_distance)

    center_points = list([(graph.nodes[center]['y'], graph.nodes[center]['x']) for center in centers])

    tsp_route = find_shortest_route_visiting_all(graph, center_points, start_lat, start_lon)

    ordered_center_points = []
    ordered_groups = []
    # Skip the first point in tsp_route as it is the depot (start point)
    for pt in tsp_route[1:]:
        try:
            idx = centers.index(pt)
        except ValueError:
            print(f"Warning: Point {pt} not found in center points.")
            continue
        ordered_center_points.append(center_points[idx])
        ordered_groups.append(groups[idx])

    robot_routes = []
    for center, group in zip(ordered_center_points, ordered_groups):
        points = list(
            [(graph.nodes[node]['y'], graph.nodes[node]['x']) for node in group])
        robot_routes.append(find_hub_and_spoke_routes(
            graph, points, center[0], center[1], stops_per_route=packages_per_robot))

    return tsp_route, robot_routes


def perform_group_clustering(graph, points, max_group_size, max_distance):
    """
    Performs KMedoids clustering on delivery points using a precomputed distance matrix.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        points (list): A list of (latitude, longitude) tuples representing delivery points.
        max_group_size (int): The maximum number of points in each group.
        max_distance (float): The maximum distance (meters) between points in a group.

    Returns:
        tuple: A tuple containing the cluster centers (node IDs) and the grouped nodes.
    """
    # Find the nearest nodes for all delivery points
    nodes = [
        ox.distance.nearest_nodes(graph, point[1], point[0])
        for point in points
    ]

    # Compute the pairwise shortest path distances between nodes
    distance_matrix = np.zeros((len(nodes), len(nodes)))
    for i, node1 in enumerate(nodes):
        for j, node2 in enumerate(nodes):
            if i != j:
                # There and back
                distance_matrix[i, j] = nx.shortest_path_length(graph, source=node1, target=node2, weight="length") \
                                      + nx.shortest_path_length(graph, source=node2, target=node1, weight="length")
            else:
                # Further than any two points on the planet
                distance_matrix[i, j] = 9e9

    # Perform KMedoids clustering
    num_clusters = len(points) // max_group_size
    kmedoids = KMedoids(n_clusters=num_clusters, metric="precomputed", random_state=42)
    labels = kmedoids.fit_predict(distance_matrix)

    # Recalculate cluster centers based on graph distances
    groups = {i: [] for i in range(num_clusters)}
    for label, node in zip(labels, nodes):
        groups[label].append(node)

    cluster_centers = []
    for i, cluster_nodes in enumerate(groups.values()):
        # Find the node in the cluster that minimizes the total distance to other nodes
        # best_center = None
        # min_total_distance = float("inf")
        # for candidate in cluster_nodes:
        #     total_distance = sum(
        #         nx.shortest_path_length(graph, source=candidate, target=other, weight="length")
        #         for other in cluster_nodes
        #     )
        #     if total_distance < min_total_distance:
        #         min_total_distance = total_distance
        #         best_center = candidate
        print(f"Beginning to find best center for cluster {i+1}/{len(groups)}...")
        best_center = find_best_center(graph, cluster_nodes)
        cluster_centers.append(best_center)

    return cluster_centers, groups


def find_best_center(graph, nodes):
    """
    Finds the best center node for a group of delivery nodes.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        nodes (list): A list of node IDs representing delivery points.

    Returns:
        int: The node ID of the best center.
    """

    best_center = None

    def to_node(candidate):
        return ox.distance.nearest_nodes(graph, candidate[1], candidate[0])

    def evaluate_candidate(candidate):
        candidate_node = to_node(candidate)
        max_distance = max(
            nx.shortest_path_length(graph, source=candidate_node, target=other, weight="length")
            + nx.shortest_path_length(graph, source=other, target=candidate_node, weight="length")
            for other in nodes
        )
        return max_distance

    lats = [graph.nodes[node]['y'] for node in nodes]
    lons = [graph.nodes[node]['x'] for node in nodes]

    lat_min = min(lats)
    lat_max = max(lats)
    lon_min = min(lons)
    lon_max = max(lons)

    def objective(trial):
        lat = trial.suggest_float("lat", lat_min, lat_max)
        lon = trial.suggest_float("lon", lon_min, lon_max)
        return evaluate_candidate((lat, lon))

    study = optuna.create_study(direction="minimize")
    study.optimize(objective, n_trials=100, show_progress_bar=True)

    best_center = to_node((study.best_params.get("lat"), study.best_params.get("lon")))

    return best_center
