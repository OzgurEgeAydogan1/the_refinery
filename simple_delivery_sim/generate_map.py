from src.get_map import get_map
from src.visualise_map import run_map_visualisation

latitude = 35.60609690772118
longitude = 139.73232924782576
distance = 1000
graph = get_map(latitude, longitude, distance=distance, network_type="drive")

if graph:
    run_map_visualisation(graph)
