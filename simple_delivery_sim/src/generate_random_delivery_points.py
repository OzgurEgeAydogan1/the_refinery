import random
import networkx as nx


def generate_random_delivery_points(graph, num_points):
    """
    Generates random points on the graph that are reachable from the center of the map.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        num_points (int): The number of random points to generate.

    Returns:
        list: A list of (latitude, longitude) tuples representing the random points.
    """
    try:
        # Get the center node of the graph
        center_node = nx.center(graph)[0]

        nodes = list(graph.nodes(data=True))
        random_points = []

        while len(random_points) < num_points:
            random_node = random.choice(nodes)
            node_id = random_node[0]

            # Check if the random node is reachable from the center node
            if nx.has_path(graph, center_node, node_id):
                lat = random_node[1]['y']
                lon = random_node[1]['x']
                random_points.append((lat, lon))

        return random_points
    except Exception as e:
        print(f"Error generating random points: {e}")
        return []
