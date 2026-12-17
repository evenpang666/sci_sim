"""PhysX to FCL conversion with mesh scaling and unique obstacle names."""
import numpy as np
from mplib import Pose
from mplib.collision_detection import fcl
from sapien import physx


def disc_envelope(radius, height, pose, count=32):
    """Circumscribe the full disc with boxes for box-vs-box SAT in FCL.

    libccd can report a collision for a 1 mm blade over a thin cylinder
    even when FCL distance returns a positive 1.35 mm. Each radial box
    covers the diametric sector +/- pi/(2*count). The union has exact
    axial thickness, zero under-coverage and at most 0.121% radial excess.
    Only used in the planner. PhysX keeps the original cylinders.
    """
    width = 2 * radius * np.tan(np.pi / (2 * count))
    for i in range(count):
        half_angle = i * np.pi / (2 * count)
        rotation = Pose(q=[np.cos(half_angle), 0, 0, np.sin(half_angle)])
        yield fcl.CollisionObject(fcl.Box(side=[2 * radius, width, height])), pose * rotation


def collision_object(component, name, box_margin=0.0):
    shapes, poses = [], []
    for shape in component.collision_shapes:
        pose = Pose(p=shape.local_pose.p, q=shape.local_pose.q)
        if isinstance(shape, physx.PhysxCollisionShapeBox):
            geometry = fcl.Box(side=(shape.half_size + box_margin) * 2)
        elif isinstance(shape, physx.PhysxCollisionShapeConvexMesh):
            geometry = fcl.Convex(vertices=shape.vertices * shape.scale, faces=shape.triangles)
        elif isinstance(shape, physx.PhysxCollisionShapeTriangleMesh):
            geometry = fcl.BVHModel()
            geometry.begin_model()
            geometry.add_sub_model(vertices=shape.vertices * shape.scale, faces=shape.triangles)
            geometry.end_model()
        elif isinstance(shape, (physx.PhysxCollisionShapeCylinder, physx.PhysxCollisionShapeCapsule)):
            kind = fcl.Cylinder if isinstance(shape, physx.PhysxCollisionShapeCylinder) else fcl.Capsule
            pose *= Pose(q=[np.sqrt(.5), 0, np.sqrt(.5), 0])
            if kind == fcl.Cylinder and (
                component.entity.name in ("chuck", "heating_plate")
                or component.entity.name.endswith(("_di_beaker_500", "_dip_carrier"))
            ):
                for part, frame in disc_envelope(shape.radius, shape.half_length * 2, pose):
                    shapes.append(part)
                    poses.append(frame)
                continue
            geometry = kind(radius=shape.radius, lz=shape.half_length * 2)
        elif isinstance(shape, physx.PhysxCollisionShapeSphere):
            geometry = fcl.Sphere(radius=shape.radius)
        elif isinstance(shape, physx.PhysxCollisionShapePlane):
            normal = pose.to_transformation_matrix()[:3, 0]
            geometry = fcl.Halfspace(n=normal, d=normal.dot(pose.p))
            pose = Pose()
        else:
            raise TypeError(f'Unsupported collision geometry: {type(shape)}')
        shapes.append(fcl.CollisionObject(geometry))
        poses.append(pose)
    if not shapes:
        return None
    return fcl.FCLObject(name, Pose(p=component.entity.pose.p, q=component.entity.pose.q), shapes, poses)
