"""Read and check the four single-mesh objects saved by RViz for the parked rack."""
import math

import numpy as np
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import CollisionObject
from scipy.spatial.transform import Rotation
from shape_msgs.msg import Mesh, MeshTriangle


def read_pose(lines):
    x, y, z = map(float, next(lines).split())
    q = np.array(next(lines).split(), dtype=float)
    if not all(map(math.isfinite, (x, y, z))) or not np.isclose(np.linalg.norm(q), 1.0):
        raise ValueError('Invalid rack mesh pose')
    return Pose(position=Point(x=x, y=y, z=z),
                orientation=Quaternion(**dict(zip('xyzw', q / np.linalg.norm(q)))))


def load_rack(path):
    objects = []
    with path.open() as lines:
        next(lines)  # RViz scene name
        for index in range(4):
            object_id = f'base_link.stl_{index}'
            if next(lines).strip() != f'* {object_id}':
                raise ValueError(f'Expected rack object {object_id}')
            obj = CollisionObject(id=object_id, pose=read_pose(lines))
            obj.header.frame_id = 'base_footprint'
            if next(lines).strip() != '1' or next(lines).strip() != 'mesh':
                raise ValueError(f'Expected a single collision mesh for {object_id}')
            vertices, triangles = map(int, next(lines).split())
            if min(vertices, triangles) < 3:
                raise ValueError(f'Empty rack mesh: {object_id}')
            mesh = Mesh()
            for _ in range(vertices):
                x, y, z = map(float, next(lines).split())
                if not all(map(math.isfinite, (x, y, z))):
                    raise ValueError('Non-finite rack vertex')
                mesh.vertices.append(Point(x=x, y=y, z=z))
            for _ in range(triangles):
                indices = list(map(int, next(lines).split()))
                if len(indices) != 3 or not all(0 <= i < vertices for i in indices):
                    raise ValueError('Invalid rack triangle')
                mesh.triangles.append(MeshTriangle(vertex_indices=indices))
            obj.meshes = [mesh]
            obj.mesh_poses = [read_pose(lines)]
            next(lines)  # display color
            if next(lines).strip() != '0':
                raise ValueError('Unexpected rack subframes')
            objects.append(obj)
        if next(lines).strip() != '.' or lines.read().strip():
            raise ValueError('Unexpected end of rack scene')
    return objects


def mesh_vertices(obj):
    vertices = np.array([(p.x, p.y, p.z) for p in obj.meshes[0].vertices])
    for pose in (obj.mesh_poses[0], obj.pose):
        q, p = pose.orientation, pose.position
        vertices = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(vertices) + [p.x, p.y, p.z]
    return vertices


def verify_rack(expected, observed):
    by_id = {obj.id: obj for obj in observed}
    for source in expected:
        obj = by_id.get(source.id)
        if (obj is None or obj.header.frame_id not in ('base_footprint', 'world')
                or len(obj.meshes) != 1 or len(obj.mesh_poses) != 1):
            raise RuntimeError(f'Missing rack geometry in MoveIt: {source.id}')
        a, b = source.meshes[0], obj.meshes[0]
        if (len(a.vertices) != len(b.vertices) or a.triangles != b.triangles
                or not np.allclose(mesh_vertices(source), mesh_vertices(obj), atol=1e-5, rtol=0)):
            raise RuntimeError(f'MoveIt rack mesh or placement mismatch: {source.id}')
