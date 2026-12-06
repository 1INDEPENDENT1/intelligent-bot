"""Build the headless acceptance world from the production drive model."""

import argparse
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import yaml

from robot_drive_model.model import generate_model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_urdf", type=Path)
    parser.add_argument("source_world", type=Path)
    parser.add_argument("config", type=Path)
    parser.add_argument("voltage", type=int, choices=(3, 6))
    parser.add_argument("output_sdf", type=Path)
    args = parser.parse_args()

    config = yaml.safe_load(args.config.read_text())
    with tempfile.TemporaryDirectory(prefix="robot-drive-acceptance-") as work:
        urdf = Path(work) / "drive.urdf"
        generate_model(args.source_urdf, urdf, config, args.voltage, 250_000_000)
        conversion = subprocess.run(
            ["gz", "sdf", "-p", str(urdf)],
            check=True,
            text=True,
            stdout=subprocess.PIPE,
        )

    model = ET.fromstring(conversion.stdout).find("model")
    if model is None:
        raise ValueError("the converted drive description has no model")
    description = args.source_urdf.parent.parent.resolve()
    for uri in model.findall(".//mesh/uri"):
        prefix = "model://robot_description/"
        if uri.text and uri.text.startswith(prefix):
            mesh = description / uri.text.removeprefix(prefix)
            if not mesh.is_file():
                raise FileNotFoundError(mesh)
            uri.text = str(mesh)
    pose = model.find("pose")
    if pose is None:
        pose = ET.SubElement(model, "pose")
    pose.text = "0 0 0.02 0 0 0"
    world = ET.parse(args.source_world)
    world.find("world").append(model)
    args.output_sdf.parent.mkdir(parents=True, exist_ok=True)
    world.write(args.output_sdf, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
