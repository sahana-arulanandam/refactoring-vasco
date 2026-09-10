import osmnx as ox


class GraphLoader:
    def __init__(self):
        pass

    def load_from_xml(self, path):
        return ox.graph_from_xml(path)