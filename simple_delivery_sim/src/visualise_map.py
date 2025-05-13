import osmnx as ox
import networkx as nx
import folium
import tempfile

from PyQt5.QtWidgets import QMainWindow, QApplication, QVBoxLayout, QWidget
from PyQt5.QtCore import QUrl
from PyQt5.QtWebEngineWidgets import QWebEngineView
import sys


class MapWindow(QMainWindow):
    def __init__(self, graph, delivery_points=None, tsp_route=None):
        super().__init__()
        self.setWindowTitle("Map Visualization")
        self.setGeometry(100, 100, 800, 600)

        map_file = self.make_tmp_file(graph, delivery_points, tsp_route)

        # Create a central widget and layout
        central_widget = QWidget()
        layout = QVBoxLayout()
        central_widget.setLayout(layout)
        self.setCentralWidget(central_widget)

        # Create a QWebEngineView to display the map
        web_view = QWebEngineView()
        web_view.load(QUrl.fromLocalFile(map_file))
        layout.addWidget(web_view)

    def make_tmp_file(self, graph, delivery_points=None, tsp_route=None):
        # Convert the graph to a GeoDataFrame
        nodes, edges = ox.graph_to_gdfs(graph)

        # Create a Folium map centered on the graph
        center = [nodes.geometry.y.mean(), nodes.geometry.x.mean()]
        folium_map = folium.Map(location=center, zoom_start=14)

        # Add edges to the map
        for _, edge in edges.iterrows():
            points = [(point[1], point[0]) for point in edge["geometry"].coords]
            folium.PolyLine(points, color="blue", weight=2.5, opacity=1).add_to(folium_map)

        # Add random points to the map
        if delivery_points:
            for lat, lon in delivery_points:
                folium.Marker(location=(lat, lon), icon=folium.Icon(color="red")).add_to(folium_map)

        # Add the route with arrows
        if tsp_route:
            for i in range(len(tsp_route) - 1):
                # Get the current and next node in the route
                current_node = tsp_route[i]
                next_node = tsp_route[i + 1]

                # Find the shortest path between the nodes
                shortest_path = nx.shortest_path(graph, source=current_node, target=next_node, weight="length")

                # Extract the coordinates of all nodes along the shortest path
                path_coords = [(graph.nodes[node]['y'], graph.nodes[node]['x']) for node in shortest_path]

                # Draw the polyline for the shortest path
                folium.PolyLine(path_coords, color="green", weight=6, opacity=0.75).add_to(folium_map)

                # Add an arrow to indicate direction at the midpoint of the path
                midpoint_index = len(path_coords) // 2
                folium.Marker(
                    location=path_coords[midpoint_index],
                    icon=folium.DivIcon(html='<div style="transform: rotate(45deg); font-size: 16px;">➡️</div>')
                ).add_to(folium_map)

        # Save the map to a temporary HTML file
        with tempfile.NamedTemporaryFile(suffix=".html", delete=False) as tmp_file:
            folium_map.save(tmp_file.name)
            return tmp_file.name


def run_map_visualisation(graph, delivery_points=None, tsp_route=None):
    """
    Visualizes the map using Folium and opens it in a browser window.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        delivery_points (list): A list of (latitude, longitude) tuples representing delivery points.
        tsp_route (list): A list of nodes representing the route.

    Returns:
        None
    """
    app = QApplication(sys.argv)
    window = MapWindow(graph, delivery_points=delivery_points, tsp_route=tsp_route)
    window.show()
    sys.exit(app.exec_())
