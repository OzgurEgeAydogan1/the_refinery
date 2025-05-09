from src.get_map import get_map
from src.visualise_map import visualise_map

location = "Tokyo, Japan"
graph = get_map(location, distance=1000)

if graph:
    visualise_map(graph)
