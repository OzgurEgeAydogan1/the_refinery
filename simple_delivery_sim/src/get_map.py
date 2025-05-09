import osmnx as ox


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
        return graph
    except Exception as e:
        print(f"Error fetching map: {e}")
        return None
