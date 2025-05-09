import osmnx as ox
import folium
import tempfile

from PyQt5.QtWidgets import QMainWindow, QApplication, QVBoxLayout, QWidget
from PyQt5.QtWebEngineWidgets import QWebEngineView
import sys


class MapWindow(QMainWindow):
    def __init__(self, graph):
        super().__init__()
        self.setWindowTitle("Map Visualization")
        self.setGeometry(100, 100, 800, 600)

        map_file = self.make_tmp_file(graph)

        self.setCentralWidget(self.web_view)
        self.setWindowTitle("Map Viewer")
        self.setGeometry(100, 100, 800, 600)

        # Create a central widget and layout
        central_widget = QWidget()
        layout = QVBoxLayout()
        central_widget.setLayout(layout)
        self.setCentralWidget(central_widget)

        # Create a QWebEngineView to display the map
        web_view = QWebEngineView()
        web_view.load(f"file://{map_file}")
        layout.addWidget(web_view)

    def make_tmp_file(self, graph):
        # Convert the graph to a GeoDataFrame
        nodes, edges = ox.graph_to_gdfs(graph)

        # Create a Folium map centered on the graph
        center = [nodes.geometry.y.mean(), nodes.geometry.x.mean()]
        folium_map = folium.Map(location=center, zoom_start=14)

        # Add edges to the map
        for _, edge in edges.iterrows():
            points = [
                (point[1], point[0]) for point in edge["geometry"].coords
            ]
            folium.PolyLine(
                points, color="blue", weight=2.5, opacity=1).add_to(folium_map)

        # Save the map to a temporary HTML file
        with tempfile.NamedTemporaryFile(suffix=".html", delete=False) as tmp_file:
            folium_map.save(tmp_file.name)
            return tmp_file.name


def run_map_visualisation(graph):
    """
    Visualizes the map using Folium and opens it in a browser window.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.

    Returns:
        None
    """
    app = QApplication(sys.argv)
    window = MapWindow(graph)
    window.show()
    sys.exit(app.exec_())
