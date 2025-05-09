import osmnx as ox


def get_map(lat: float, lon: float, distance: int = 1000):
    """
    Fetches a map of the specified location using OpenStreetMap data.

    Args:
        location (str): The name of the location (e.g., "New York City").
        distance (int): The radius (in meters) around the location to fetch the map.

    Returns:
        networkx.MultiDiGraph: The graph representation of the map.
    """
    try:
        graph = ox.graph_from_point(
            (lat, lon), distance, network_type="drive")
        return graph
    except Exception as e:
        print(f"Error fetching map: {e}")
        return None
