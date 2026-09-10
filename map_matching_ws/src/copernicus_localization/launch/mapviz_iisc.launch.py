import launch
import launch_ros.actions
from os.path import join
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg = get_package_share_directory("copernicus_localization")
    # Force MapViz to load our pre-configured file from the package.
    # Without this parameter, mapviz defaults to ~/.mapviz_config which
    # does NOT have our /matched_navsat or /osm_roads_viz displays.
    mapviz_config_path = join(pkg, 'config', 'mapviz_config')

    return launch.LaunchDescription([

        # initialize_origin publishes map→wgs84 transform.
        # Must start BEFORE mapviz so the transform exists when MapViz subscribes.
        # Named origin "Vayu" reads coords from params — no GPS fix needed.
        # use_sim_time: True — timestamp must match MapViz's clock.
        launch_ros.actions.Node(
            package="swri_transform_util",
            executable="initialize_origin.py",
            name="initialize_origin",
            parameters=[
                {"local_xy_frame":  "map"},
                {"local_xy_origin": "Vayu"},
                {"local_xy_origins": """[
                    {"name": "airl_parking",
                        "latitude":  13.025950446527009,
                        "longitude": 77.5632807323594,
                        "altitude":  0.0,
                        "heading":   1.57},
                    {"name": "airl_intersection",
                        "latitude":  13.025991619531904,
                        "longitude": 77.56380096143982,
                        "altitude":  0.0,
                        "heading":   1.57},
                    {"name": "cps_copernicus_7",
                        "latitude":  13.022140499999999,
                        "longitude": 77.5641837,
                        "altitude":  0.0,
                        "heading":   0.0},
                    {"name": "chemistry",
                        "latitude":  13.025676899999999,
                        "longitude": 77.5639482,
                        "altitude":  0.0,
                        "heading":   0.0},
                    {"name": "Vayu",
                        "latitude":  13.0267685,
                        "longitude": 77.5627031,
                        "altitude":  0.0,
                        "heading":   0.0},
                ]"""},
                {"use_sim_time": True},
            ]
        ),

        launch_ros.actions.Node(
            package="mapviz",
            executable="mapviz",
            name="mapviz",
            parameters=[
                {"use_sim_time": True},
                # Load our package config — not ~/.mapviz_config
                {"config": mapviz_config_path},
            ]
        ),

    ])
