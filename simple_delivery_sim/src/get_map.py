import osmnx as ox


def get_map(location: str, distance: int = 1000):
    """
    Fetches a map of the specified location using OpenStreetMap data.

    Args:
        location (str): The name of the location (e.g., "New York City").
        distance (int): The radius (in meters) around the location to fetch the map.

    Returns:
        networkx.MultiDiGraph: The graph representation of the map.
    """
    try:
        graph = ox.graph_from_place(
            location, network_type="drive", dist=distance)
        return graph
    except Exception as e:
        print(f"Error fetching map: {e}")
        return None
