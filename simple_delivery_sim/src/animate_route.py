import osmnx as ox
import networkx as nx
import folium
import tempfile
import math

from PyQt5.QtWidgets import QMainWindow, QApplication, QVBoxLayout, QWidget, QLabel
from PyQt5.QtCore import QUrl, QTimer, Qt
from PyQt5.QtWebEngineWidgets import QWebEngineView
import sys


class AnimatedMapWindow(QMainWindow):
    def __init__(self, graph, tsp_route, delay=1000, last_n=5):
        """
        Initializes the animated map window.

        Args:
            graph (networkx.MultiDiGraph): The graph representation of the map.
            tsp_route (list): A list of nodes representing the route.
            delay (int): Delay between frames in milliseconds.
            last_n (int): Number of last stops to display.
        """
        super().__init__()
        self.setWindowTitle("Animated Route Visualization")
        self.setGeometry(100, 100, 800, 600)

        self.graph = graph
        self.tsp_route = tsp_route
        self.delay = int(delay)
        self.last_n = last_n
        self.current_index = 0

        # Create a central widget and layout
        central_widget = QWidget()
        layout = QVBoxLayout()
        central_widget.setLayout(layout)
        self.setCentralWidget(central_widget)

        # Create a QWebEngineView to display the map
        self.web_view = QWebEngineView()
        layout.addWidget(self.web_view)

        # Create a label for the progress counter
        self.progress_label = QLabel(self)
        self.progress_label.setStyleSheet("font-size: 16px; color: black;")
        self.progress_label.setAlignment(Qt.AlignRight)
        layout.addWidget(self.progress_label)

        # Start the animation
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_map)
        self.timer.start(self.delay)

    def update_map(self):
        """
        Updates the map for the current frame of the animation.
        """
        # Get the current segment of the route
        if self.current_index >= len(self.tsp_route):
            self.current_index = 0  # Restart the animation

        # Get the last N stops to display
        start_index = max(0, self.current_index - self.last_n)
        visible_route = self.tsp_route[start_index:self.current_index + 1]

        # Generate the map
        map_file = self.make_tmp_file(self.graph, visible_route)

        # Update the web view
        self.web_view.load(QUrl.fromLocalFile(map_file))

        # Update the progress counter
        self.progress_label.setText(f"{self.current_index + 1} / {len(self.tsp_route)}")

        # Move to the next frame
        self.current_index += 1

    def make_tmp_file(self, graph, visible_route):
        """
        Creates a temporary HTML file for the current frame of the animation.

        Args:
            graph (networkx.MultiDiGraph): The graph representation of the map.
            visible_route (list): The visible portion of the route.

        Returns:
            str: The path to the temporary HTML file.
        """
        # Convert the graph to a GeoDataFrame
        nodes, edges = ox.graph_to_gdfs(graph)

        # Create a Folium map centered on the graph
        center = [nodes.geometry.y.mean(), nodes.geometry.x.mean()]
        folium_map = folium.Map(location=center, zoom_start=14)

        # Add edges to the map
        for _, edge in edges.iterrows():
            points = [(point[1], point[0]) for point in edge["geometry"].coords]
            folium.PolyLine(points, color="blue", weight=2.5, opacity=1).add_to(folium_map)

        # Add the visible route with arrows
        for i in range(len(visible_route) - 1):
            current_node = visible_route[i]
            next_node = visible_route[i + 1]

            # Find the shortest path between the nodes
            shortest_path = nx.shortest_path(graph, source=current_node, target=next_node, weight="length")

            # Extract the coordinates of all nodes along the shortest path
            path_coords = [(graph.nodes[node]['y'], graph.nodes[node]['x']) for node in shortest_path]

            # Draw the polyline for the shortest path
            folium.PolyLine(path_coords, color="green", weight=6, opacity=0.75).add_to(folium_map)

            # Add an arrow to indicate direction at the midpoint of the path
            if len(path_coords) > 1:
                midpoint_index = len(path_coords) // 2
                start = path_coords[midpoint_index - 1]
                end = path_coords[midpoint_index]

                # Calculate the angle of the arrow
                angle = math.degrees(math.atan2(end[0] - start[0], end[1] - start[1]))

                # Add the arrow marker
                folium.Marker(
                    location=path_coords[midpoint_index],
                    icon=folium.DivIcon(html=f'<div style="transform: rotate({angle}deg); font-size: 16px;">➡️</div>')
                ).add_to(folium_map)

        # Save the map to a temporary HTML file
        with tempfile.NamedTemporaryFile(suffix=".html", delete=False) as tmp_file:
            folium_map.save(tmp_file.name)
            return tmp_file.name


def run_animated_map_visualisation(graph, tsp_route, delay=1000, last_n=5):
    """
    Runs the animated map visualization.

    Args:
        graph (networkx.MultiDiGraph): The graph representation of the map.
        tsp_route (list): A list of nodes representing the route.
        delay (int): Delay between frames in milliseconds.
        last_n (int): Number of last stops to display.

    Returns:
        None
    """
    app = QApplication(sys.argv)
    window = AnimatedMapWindow(graph, tsp_route, delay=delay, last_n=last_n)
    window.show()
    sys.exit(app.exec_())
