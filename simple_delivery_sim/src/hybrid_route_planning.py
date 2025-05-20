import networkx as nx
import osmnx as ox

import numpy as np
from sklearn.cluster import DBSCAN, KMeans
from src.route_planning import find_shortest_route_visiting_all, find_hub_and_spoke_routes


def find_best_hybrid_route(graph, delivery_points, start_lat, start_lon, max_distance=50, num_robots=4, packages_per_robot=1):
    """
    Plans a hybrid route that combines the van and robot routes.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        points (list): A list of (latitude, longitude) tuples representing delivery points.
        max_distance (float): The maximum radius (meters) robots will travel from the van.
        num_robots (int): The number of robots to use for delivery.
        packages_per_robot (int): The number of packages each robot can carry.
    """
    centers, groups = perform_group_clustering(
        graph, delivery_points,
        max_group_size=num_robots * packages_per_robot,
        max_distance=max_distance)

    tsp_route = find_shortest_route_visiting_all(graph, centers, start_lat, start_lon)
    robot_routes = [
        find_hub_and_spoke_routes(
            graph, group, center[0], center[1], stops_per_route=packages_per_robot)
        for center, group in zip(centers, groups.values())
    ]

    return tsp_route, robot_routes


def perform_group_clustering(graph, points, max_group_size, max_distance):
    """
    Performs DBSCAN clustering on delivery points to group them based on proximity.
    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        points (list): A list of (latitude, longitude) tuples representing delivery points.
        max_group_size (int): The maximum number of points in each group.
        max_distance (float): The maximum distance (meters) between points in a group for DBSCAN clustering.

    Returns:
        list: The shortest route visiting all groups.
    """

    points_array = np.array(points)
    kmeans = KMeans(n_clusters=len(points) // max_group_size, random_state=0).fit(points_array)
    cluster_centers = kmeans.cluster_centers_
    labels = kmeans.labels_
    groups = {}
    for label, point in zip(labels, points):
        if label not in groups:
            groups[label] = []
        groups[label].append(point)
    return cluster_centers, groups

    # Find the nearest nodes for all delivery points
    nodes = [
        ox.distance.nearest_nodes(graph, point[1], point[0])
        for point in points
    ]
    distance_matrix = np.zeros((len(nodes), len(nodes)))
    for i, node1 in enumerate(nodes):
        for j, node2 in enumerate(nodes):
            if i != j:
                distance_matrix[i, j] = nx.shortest_path_length(graph, source=node1, target=node2, weight="length")
            else:
                # Further than any two points on the planet
                distance_matrix[i, j] = 9e9

    unassigned_points = set(range(len(points)))
    groups = []
    group_centers = []

    while unassigned_points:
        best_center = None
        best_coverage = set()
        for candidate in unassigned_points:
            # Find all points within the max radius of the candidate
            coverage = {i for i in unassigned_points if distance_matrix[candidate, i] <= max_distance}
            if len(coverage) > len(best_coverage):
                best_center = candidate
                best_coverage = coverage
        print(len(unassigned_points), len(best_coverage))
        group_centers.append(points[best_center])
        groups.append(best_coverage)
        unassigned_points -= best_coverage
    return group_centers, groups

    # Group nearby points using DBSCAN
    clustering = DBSCAN(eps=max_distance, min_samples=1, metric="precomputed").fit(distance_matrix)

    # Group points by cluster
    labels = clustering.labels_
    groups = {}
    for label, point in zip(labels, points):
        if label not in groups:
            groups[label] = []
        groups[label].append(point)

    # Step 2: Find the center of each group
    group_centers = []
    for group_points in groups.values():
        if len(group_points) > max_group_size:
            raise ValueError(f"Group size exceeds max_group_size: {len(group_points)} > {max_group_size}")

        # Find the geometric median as the center of the group
        group_array = np.array(group_points)
        center = geometric_median(group_array)
        group_centers.append(center)

    return group_centers, groups


def geometric_median(points, max_iter=100, tol=1e-5):
    """
    Finds the geometric median of a set of points using Weiszfeld's algorithm.

    Args:
        points (numpy.ndarray): An array of shape (n, 2) representing the points.
        max_iter (int): The maximum number of iterations.
        tol (float): The tolerance for convergence.

    Returns:
        tuple: The geometric median as a (latitude, longitude) tuple.
    """
    median = np.mean(points, axis=0)
    for _ in range(max_iter):
        distances = np.linalg.norm(points - median, axis=1)
        nonzero_distances = distances[distances > 0]
        if len(nonzero_distances) == 0:
            break
        weights = 1 / nonzero_distances
        new_median = np.average(points[distances > 0], axis=0, weights=weights)
        if np.linalg.norm(new_median - median) < tol:
            return tuple(new_median)
        median = new_median
    return tuple(median)
