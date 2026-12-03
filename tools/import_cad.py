"""Rebuild the visualization URDF and STL files from the Model 1 STEP and original URDF."""

import argparse
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import cadquery as cq
import numpy as np
from scipy.spatial import ConvexHull


PACKAGE = Path(__file__).resolve().parents[1] / "src/model1_description"


def save_convex_collision(shapes, destination):
    vertices = np.array([
        vertex.toTuple()
        for shape in shapes
        for vertex in shape.tessellate(0.0005, 0.18)[0]
    ])
    hull = ConvexHull(vertices)
    with destination.open("wb") as output:
        output.write(b"Model 1 convex collision".ljust(80, b"\0"))
        output.write(struct.pack("<I", len(hull.simplices)))
        for simplex, plane in zip(hull.simplices, hull.equations):
            triangle = vertices[simplex]
            normal = plane[:3]
            if np.dot(np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0]), normal) < 0:
                triangle = triangle[[0, 2, 1]]
            output.write(struct.pack("<12fH", *normal, *triangle.ravel(), 0))


def add_mesh(link, tag, mesh_name):
    element = ET.SubElement(link, tag, name=mesh_name)
    geometry = ET.SubElement(element, "geometry")
    ET.SubElement(geometry, "mesh", filename=f"package://model1_description/meshes/{mesh_name}.stl")
    return element


def add_frame(robot, name, parent, xyz, rpy="0 0 0"):
    ET.SubElement(robot, "link", name=name)
    joint = ET.SubElement(robot, "joint", name=f"{name}_joint", type="fixed")
    ET.SubElement(joint, "parent", link=parent)
    ET.SubElement(joint, "child", link=name)
    ET.SubElement(joint, "origin", xyz=xyz, rpy=rpy)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("original_urdf", type=Path)
    args = parser.parse_args()
    assembly = cq.Assembly.importStep(str(args.step))
    robot = ET.parse(args.original_urdf).getroot()
    parts = {name: part for name, part in assembly.objects.items() if part.shapes}
    moving = {joint.find("child").get("link"): joint for joint in robot.findall("joint")}
    groups = {link.get("name"): [] for link in robot.findall("link")}
    for name in parts:
        if name in moving:
            link = name
        elif name.endswith("_shaft") and name.removesuffix("_shaft") in moving:
            link = name.removesuffix("_shaft")
        elif name == "propeller_hub" or name.startswith("blade_"):
            link = "propeller"
        else:
            link = "base_link"
        groups[link].append(name)

    for link in robot.findall("link"):
        name = link.get("name")
        joint = moving.get(name)
        pivot = (0.0, 0.0, 0.0) if joint is None else tuple(
            1000 * float(component) for component in joint.find("origin").get("xyz").split()
        )
        for visual in link.findall("visual"):
            link.remove(visual)

        collision_shapes = []
        for part_name in groups[name]:
            part = parts[part_name]
            shape = cq.Compound.makeCompound(part.shapes).located(part.loc)
            local_shape = shape.translate(tuple(-value for value in pivot)).scale(0.001)
            mesh_name = part_name.replace("-", "neg_")
            local_shape.exportStl(str(PACKAGE / "meshes" / f"{mesh_name}.stl"), 0.0002, 0.15)
            visual = add_mesh(link, "visual", mesh_name)
            material = ET.SubElement(visual, "material", name=f"{mesh_name}_color")
            ET.SubElement(material, "color", rgba=" ".join(f"{c:.4f}" for c in part.color.toTuple()))
            if name == "base_link" and part_name in ("pressure_shell", "nose_fairing", "tail_fairing"):
                collision_shapes.append(local_shape)
            elif part_name == name or part_name == "propeller_hub" or part_name.startswith("blade_"):
                collision_shapes.append(local_shape)

        # Keep separate propeller hulls so the gaps between blades remain open.
        collision_groups = [[shape] for shape in collision_shapes] if name == "propeller" else [collision_shapes]
        for index, shapes in enumerate(collision_groups):
            mesh_name = f"{name}_collision_{index}"
            save_convex_collision(shapes, PACKAGE / "meshes" / f"{mesh_name}.stl")
            add_mesh(link, "collision", mesh_name)

    ET.SubElement(moving["propeller"], "limit", effort="0.5", velocity="100")
    add_frame(robot, "camera_link", "base_link", "0.573 0 0")
    add_frame(robot, "camera_optical_frame", "camera_link", "0 0 0", "-1.57079632679 0 -1.57079632679")
    add_frame(robot, "sonar_link", "base_link", "0.540 0 -0.038")
    add_frame(robot, "imu_link", "base_link", "0.220 0 -0.010")
    add_frame(robot, "pressure_link", "base_link", "0 0 -0.090")
    robot.insert(0, ET.Comment(" Preliminary CAD-based inertials and actuator limits. SI units. "))
    ET.indent(robot)
    ET.ElementTree(robot).write(PACKAGE / "urdf/model1.urdf", xml_declaration=True, encoding="utf-8")


if __name__ == "__main__":
    main()
