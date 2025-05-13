import osmnx as ox
import networkx as nx


def get_map(lat: float, lon: float, distance: int = 1000, network_type="drive"):
    """
    Fetches a map of the specified location using OpenStreetMap data.

    Args:
        lat (float): Latitude of the location.
        lon (float): Longitude of the location.
        distance (int): The radius (in meters) around the location to fetch the map.
        network_type (str): The type of network to fetch. Options include 'drive', 'walk', 'bike', etc.

    Returns:
        networkx.MultiDiGraph: The graph representation of the map.
    """
    try:
        graph = ox.graph_from_point(
            (lat, lon), distance, network_type=network_type)
        if not nx.is_strongly_connected(graph):
            print("Graph is not strongly connected. Using the largest strongly connected component.")
            # If the graph is not strongly connected, we can use the largest strongly connected component
            largest_scc = max(nx.strongly_connected_components(graph), key=len)
            graph = graph.subgraph(largest_scc).copy()
        return graph
    except Exception as e:
        print(f"Error fetching map: {e}")
        return None
