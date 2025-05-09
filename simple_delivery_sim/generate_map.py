from src.get_map import get_map
from src.visualise_map import run_map_visualisation

latitude = 34.676293
longitude = -84.519354
graph = get_map(latitude, longitude, distance=1000)

if graph:
    run_map_visualisation(graph)
