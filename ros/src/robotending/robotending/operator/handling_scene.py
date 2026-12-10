"""PickDock CAD collision bodies; never clears another feature's scene objects."""

import numpy as np
from geometry_msgs.msg import Point
from moveit_msgs.msg import (AllowedCollisionEntry, AttachedCollisionObject, CollisionObject,
                            PlanningScene, PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive
from robotending_core.arm.robot_model import load_stl
from .handling_motion import pose_message
from .handling_geometry import tcp


PREFIX = "robotending_handling_"
TOUCH = ["finger_left_link", "finger_right_link"]


class HandlingScene:
    def __init__(self, task):
        self.task = task
        self.apply = task.owner.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get = task.owner.create_client(GetPlanningScene, "/get_planning_scene")
        self.meshes = {}
        self.board = None
        self.attached = False

    def ready(self):
        return self.apply.service_is_ready() and self.get.service_is_ready()

    def load(self):
        for name, file in (("dock", "pickdock-base.stl"), ("fixture", "pickdock-cassette.stl")):
            triangles = load_stl(self.task.owner.share / "models" / file)*.001
            vertices = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in triangles.reshape(-1, 3)]
            self.meshes[name] = Mesh(vertices=vertices, triangles=[
                MeshTriangle(vertex_indices=[i, i+1, i+2]) for i in range(0, len(vertices), 3)])

    def body(self, name, transform):
        body = CollisionObject(id=PREFIX+name, operation=CollisionObject.ADD,
                               meshes=[self.meshes[name]], mesh_poses=[pose_message(transform)])
        body.header.frame_id = "base_link"
        return body

    async def submit(self, scene):
        scene.is_diff = True
        scene.robot_state.is_diff = True
        result = await self.task.wait(self.apply.call_async(ApplyPlanningScene.Request(scene=scene)), 8)
        if not result.success: raise ValueError("MoveIt 未接受夹具碰撞场景")

    async def setup(self, board, *, fixture=True, destination=None):
        self.board = board.copy()
        if not self.meshes: await self.task.compute(self.load)
        current = await self.task.wait(self.get.call_async(GetPlanningScene.Request(
            components=PlanningSceneComponents(components=(PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
                                                         | PlanningSceneComponents.WORLD_OBJECT_NAMES)))), 5)
        scene = PlanningScene()
        if not self.task.loaded and any(body.object.id == PREFIX+"fixture"
                for body in current.scene.robot_state.attached_collision_objects):
            scene.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name="gripper_tcp",
                object=CollisionObject(id=PREFIX+"fixture", operation=CollisionObject.REMOVE))]
        scene.world.collision_objects = [self.body("dock", board)]
        if fixture: scene.world.collision_objects.append(self.body("fixture", board))
        # The CAD mounting surface is the tabletop. The table extends below it.
        table_pose = board.copy()
        table_pose[:3, 3] -= board[:3, 2]*.01
        table = CollisionObject(id=PREFIX+"table", operation=CollisionObject.ADD,
            primitives=[SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.4, 1.4, .02])],
            primitive_poses=[pose_message(table_pose)])
        table.header.frame_id = "base_link"
        scene.world.collision_objects.append(table)
        if destination is not None:
            dock = self.body("dock", destination); dock.id = PREFIX+"destination"
            scene.world.collision_objects.append(dock)
        elif any(body.id == PREFIX+"destination" for body in current.scene.world.collision_objects):
            scene.world.collision_objects.append(CollisionObject(id=PREFIX+"destination", operation=CollisionObject.REMOVE))
        await self.submit(scene)
        await self.contacts(False)

    async def search(self):
        """Discard stale workpiece estimates, preserving measured table/environment."""
        current = await self.task.wait(self.get.call_async(GetPlanningScene.Request(
            components=PlanningSceneComponents(components=(PlanningSceneComponents.WORLD_OBJECT_NAMES
                                                         | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)))), 5)
        if self.task.loaded: raise ValueError("仍持有夹具，不能重新搜索")
        scene = PlanningScene()
        if any(body.object.id == PREFIX+"fixture" for body in current.scene.robot_state.attached_collision_objects):
            scene.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name="gripper_tcp",
                object=CollisionObject(id=PREFIX+"fixture", operation=CollisionObject.REMOVE))]
        scene.world.collision_objects = [CollisionObject(id=body.id, operation=CollisionObject.REMOVE)
            for body in current.scene.world.collision_objects
            if body.id in {PREFIX+"dock", PREFIX+"fixture", PREFIX+"destination"}]
        await self.submit(scene)
        await self.contacts(False)
        self.board, self.attached = None, False

    async def contacts(self, fingers):
        response = await self.task.wait(self.get.call_async(GetPlanningScene.Request(
            components=PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX))), 5)
        matrix = response.scene.allowed_collision_matrix
        pairs = [(PREFIX+"fixture", PREFIX+"dock", True),
                 (PREFIX+"fixture", PREFIX+"destination", True)]
        pairs += [(PREFIX+"fixture", link, fingers) for link in TOUCH]
        for first, second, allowed in pairs:
            for name in (first, second):
                if name not in matrix.entry_names:
                    for row in matrix.entry_values: row.enabled.append(False)
                    matrix.entry_names.append(name)
                    matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
            a, b = matrix.entry_names.index(first), matrix.entry_names.index(second)
            matrix.entry_values[a].enabled[b] = matrix.entry_values[b].enabled[a] = allowed
        await self.submit(PlanningScene(allowed_collision_matrix=matrix))

    async def adjust(self, board):
        scene = PlanningScene()
        scene.world.collision_objects = [self.body("dock", board), self.body("fixture", board)]
        await self.submit(scene)
        self.board = board.copy()

    async def attach(self):
        transform = np.linalg.inv(tcp(self.task.owner.snapshot_model, self.task.motion.q())[0])@self.board
        body = self.body("fixture", transform)
        body.header.frame_id = "gripper_tcp"
        scene = PlanningScene()
        # MoveIt removes the world body as part of attaching it. A second
        # REMOVE in the same diff would fail after that implicit removal.
        scene.robot_state.attached_collision_objects = [AttachedCollisionObject(
            link_name="gripper_tcp", object=body, touch_links=TOUCH)]
        await self.submit(scene)
        self.attached = True

    async def detach(self, board):
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name="gripper_tcp",
            object=CollisionObject(id=PREFIX+"fixture", operation=CollisionObject.REMOVE))]
        scene.world.collision_objects = [self.body("fixture", board)]
        await self.submit(scene)
        self.attached = False
