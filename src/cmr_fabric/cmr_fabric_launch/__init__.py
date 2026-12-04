"""Launch installed Fabric configurations."""

from pathlib import Path
import tomllib

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def fabric_composition(package, namespace, *, conditions=None):
    """Start the Fabric managers and one node for each installed TOML file."""
    conditions = conditions or {}
    config_directory = Path(get_package_share_directory(package)) / 'config'
    nodes = [
        Node(package='cmr_fabric', executable=executable, namespace=namespace)
        for executable in ('fault_handler', 'lifecycle_manager')
    ]
    for config_file in sorted(config_directory.glob('*.toml')):
        with config_file.open('rb') as config_stream:
            config = tomllib.load(config_stream)
        name = config['name']
        nodes.append(Node(
            package=config['package'], executable=config['executable'],
            name=name, exec_name=name, condition=conditions.get(name),
            parameters=[{'config_path': str(config_file), 'composition_ns': namespace}],
        ))
    return nodes
