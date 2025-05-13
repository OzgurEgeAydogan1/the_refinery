import random
import networkx as nx


def generate_random_delivery_points(graph, num_points):
    """
    Generates random points on the graph.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        num_points (int): The number of random points to generate.

    Returns:
        list: A list of (latitude, longitude) tuples representing the random points.
    """
    try:
        nodes = list(graph.nodes(data=True))
        random_points = []

        for _ in range(num_points):
            random_node = random.choice(nodes)
            lat = random_node[1]['y']
            lon = random_node[1]['x']
            random_points.append((lat, lon))

        return random_points
    except Exception as e:
        print(f"Error generating random points: {e}")
        return []
