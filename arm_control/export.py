import blenderproc as bproc
import numpy as np
import mathutils
from pathlib import Path
import os
import trimesh

import mujoco
import numpy as np
from pathlib import Path


class MuJoCoMeshExtractor:
    def __init__(self, xml_path):
        """
        简洁的MuJoCo网格信息提取器

        Args:
            xml_path: MuJoCo XML文件路径
        """
        self.xml_path = xml_path
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        for i in range(10):
            mujoco.mj_forward(self.model, self.data)

    def get_all_meshes(self):
        """
        获取所有网格信息

        Returns:
            list: 包含所有网格信息的列表
        """
        meshes = []

        # 获取所有几何体
        for geom_id in range(self.model.ngeom):
            geom_info = self._extract_geometry_info(geom_id)
            if geom_info:
                meshes.append(geom_info)

        return meshes

    def _extract_geometry_info(self, geom_id):
        """提取单个几何体信息"""
        # 基本信息
        geom_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id)
        geom_type = self.model.geom_type[geom_id]

        if geom_name is None:
            geom_name = f"geom_{geom_id}"

        # 位置和旋转
        position = self.data.geom_xpos[geom_id].copy()
        quat = self.model.geom_quat[geom_id]
        rot_ls = np.zeros(9)
        mujoco.mju_quat2Mat(rot_ls, quat)
        local_rot = rot_ls.reshape(3, 3)
        rotation_matrix = self.data.geom_xmat[geom_id].copy().reshape(3, 3)

        rotation_matrix = local_rot @ rotation_matrix  # 合并本地旋转和全局旋转

        # 颜色
        rgba = self.model.geom_rgba[geom_id].copy()

        # 尺寸
        size = self.model.geom_size[geom_id].copy()

        # 几何体信息
        geom_info = {
            "id": geom_id,
            "name": geom_name,
            "type": self._get_type_name(geom_type),
            "position": position.tolist(),
            "rotation_matrix": rotation_matrix.tolist(),
            "rgba": rgba.tolist(),
            "size": size.tolist(),
            "mesh_file": None,
            "mesh_name": None,
        }

        # 如果是mesh类型，获取mesh文件路径
        if geom_type == mujoco.mjtGeom.mjGEOM_MESH:
            mesh_id = self.model.geom_dataid[geom_id]
            mesh_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_MESH, mesh_id)
            if mesh_name is not None:
                geom_info["mesh_name"] = mesh_name
                mesh_file = self._get_mesh_file_path(mesh_name)
                if mesh_name == "base_0":
                    print(
                        f"{geom_id}, {mesh_id}找到mesh: {mesh_name}，位置: {position},旋转：{rotation_matrix} 尺寸: {size}"
                    )
                if mesh_file:
                    geom_info["mesh_file"] = mesh_file
        else:
            geom_info["mesh_name"] = geom_name

        return geom_info

    def _get_mesh_file_path(self, mesh_name):
        """获取mesh文件路径"""
        # MuJoCo内部存储了mesh文件路径，但不直接暴露
        # 这里通过模型的mesh目录和mesh名称推断
        try:
            # 获取编译器设置的mesh目录
            xml_dir = Path(self.xml_path).parent

            # 常见的mesh文件扩展名
            extensions = [".stl", "STL", ".obj", ".dae", ".ply"]

            # 在mesh目录中搜索
            mesh_dirs = [
                xml_dir / "meshes",
                xml_dir / "assets",
                xml_dir,
            ]

            for mesh_dir in mesh_dirs:
                if mesh_dir.exists():
                    for ext in extensions:
                        # 直接匹配
                        mesh_file = mesh_dir / f"{mesh_name}{ext}"
                        if mesh_file.exists():
                            return str(mesh_file)

                        # 递归搜索
                        for mesh_file in mesh_dir.rglob(f"{mesh_name}{ext}"):
                            return str(mesh_file)

                        # 搜索包含mesh名称的文件
                        for mesh_file in mesh_dir.rglob(f"*{mesh_name}*{ext}"):
                            return str(mesh_file)

            return None

        except Exception as e:
            print(f"搜索mesh文件时出错: {e}")
            return None

    def _get_type_name(self, geom_type):
        """获取几何体类型名称"""
        type_names = {
            mujoco.mjtGeom.mjGEOM_PLANE: "plane",
            mujoco.mjtGeom.mjGEOM_BOX: "box",
            mujoco.mjtGeom.mjGEOM_SPHERE: "sphere",
            mujoco.mjtGeom.mjGEOM_CYLINDER: "cylinder",
            mujoco.mjtGeom.mjGEOM_CAPSULE: "capsule",
            mujoco.mjtGeom.mjGEOM_MESH: "mesh",
        }
        return type_names.get(geom_type, f"type_{geom_type}")

    def print_summary(self):
        """打印摘要信息"""
        meshes = self.get_all_meshes()

        print(f"=== MuJoCo场景信息摘要 ===")
        print(f"XML文件: {self.xml_path}")
        print(f"总几何体数量: {len(meshes)}")

        # 按类型统计
        type_count = {}
        mesh_files = []

        for mesh in meshes:
            geom_type = mesh["type"]
            type_count[geom_type] = type_count.get(geom_type, 0) + 1

            if mesh["mesh_file"]:
                mesh_files.append(mesh["mesh_file"])

        print(f"\n几何体类型统计:")
        for geom_type, count in type_count.items():
            print(f"  {geom_type}: {count}")

        print(f"\n找到的mesh文件:")
        for mesh_file in set(mesh_files):
            print(f"  {mesh_file}")

        print(f"\n详细信息:")
        for mesh in meshes:
            pos = mesh["position"]
            rgba = mesh["rgba"]
            print(
                f"  {mesh['name']}: {mesh['type']} at ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) color({rgba[0]:.2f}, {rgba[1]:.2f}, {rgba[2]:.2f}, {rgba[3]:.2f})"
            )
            if mesh["mesh_file"]:
                print(f"    -> {mesh['mesh_file']}")

        return meshes


def extract_meshes(xml_path):
    """
    简单的提取函数

    Args:
        xml_path: XML文件路径

    Returns:
        list: 网格信息列表
    """
    extractor = MuJoCoMeshExtractor(xml_path)
    return extractor.get_all_meshes()


def main_export(xml_file="main.xml"):
    """使用示例"""
    try:
        # 创建提取器
        extractor = MuJoCoMeshExtractor(xml_file)

        # 获取所有网格信息
        meshes = extractor.get_all_meshes()

        # 打印摘要
        extractor.print_summary()

        # 也可以直接使用简单函数
        # meshes = extract_meshes(xml_file)

        # 访问特定信息
        # print(f"\n=== 使用示例 ===")
        # for mesh in meshes:
        #     if mesh["mesh_file"]:
        #         print(f"Mesh: {mesh['mesh_name']}")
        #         print(f"  类型: {mesh['type']}")
        #         print(f"  文件: {mesh['mesh_file']}")
        #         print(f"  位置: {mesh['position']}")
        #         print(f"  尺寸: {mesh['size']}")
        #         print(f"  旋转矩阵: {mesh['rotation_matrix']}")
        #         print(f"  颜色: {mesh['rgba']}")
        #         print()
        return meshes

    except Exception as e:
        print(f"错误: {e}")
        import traceback

        traceback.print_exc()


class BlenderProcMeshRecreator:
    def __init__(self, width=640, height=480):
        """
        BlenderProc网格重建器

        Args:
            width: 渲染宽度
            height: 渲染高度
        """
        # 初始化BlenderProc
        bproc.init()
        bproc.camera.set_resolution(width, height)

        # 设置默认相机内参
        self._setup_camera_intrinsics(width, height)

        # 存储创建的对象
        self.objects = []

    def _setup_camera_intrinsics(self, width, height):
        """设置相机内参"""
        fx = fy = 600.0
        cx = width / 2.0
        cy = height / 2.0

        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float32)

        bproc.camera.set_intrinsics_from_K_matrix(K, width, height)

    def recreate_meshes(self, mesh_data):
        """
        在BlenderProc中重建所有网格

        Args:
            mesh_data: 从MuJoCo提取的网格信息列表
        """
        print(f"开始在BlenderProc中重建 {len(mesh_data)} 个几何体...")

        for i, mesh_info in enumerate(mesh_data):
            try:
                obj = self._create_single_mesh(mesh_info, i)
                if obj:
                    self.objects.append(obj)
                    print(
                        f"✓ 创建: {mesh_info.get('mesh_name', 'unnamed')} ({mesh_info['type']})"
                    )

            except Exception as e:
                print(mesh_info)
                print(f"✗ 创建失败: {mesh_info.get('mesh_name', 'unnamed')} - {e}")

        print(f"重建完成: {len(self.objects)} 个对象")
        return self.objects

    def _create_single_mesh(self, mesh_info, index):
        """创建单个网格对象"""
        # 提取信息
        position = mesh_info["position"]
        rotation_matrix = np.array(mesh_info["rotation_matrix"])
        rgba = mesh_info["rgba"]
        size = mesh_info["size"]
        mesh_type = mesh_info["type"]
        mesh_file = mesh_info.get("mesh_file")
        mesh_name = mesh_info.get("mesh_name", f"object_{index}")

        # 创建对象
        if mesh_type == "mesh" and mesh_file and os.path.exists(mesh_file):
            obj = self._load_mesh_file(mesh_file, position)
        else:
            obj = self._create_primitive(mesh_type, size, position)

        if obj:
            # 设置材质和颜色
            self._apply_rotation(obj, rotation_matrix)
            self._apply_material(obj, rgba, mesh_name)

            # 设置名称
            obj.set_name(mesh_name)
            obj.set_cp("category_id", index)

        return obj

    def _load_mesh_file(self, mesh_file, position):
        """加载mesh文件"""
        try:
            mesh_path = Path(mesh_file)

            # 直接加载OBJ等格式
            objs = bproc.loader.load_obj(str(mesh_path))
            obj = objs[0] if objs else None

            if obj:
                obj.set_location(position)

            return obj

        except Exception as e:
            print(f"加载mesh文件失败 {mesh_file}: {e}")
            return None

    def _create_primitive(self, mesh_type, size, position):
        """创建基本几何体"""
        try:
            if mesh_type == "box":
                # size是半尺寸，需要转换为全尺寸
                scale = [s for s in size[:3]]
                obj = bproc.object.create_primitive(
                    "CUBE", scale=scale, location=position
                )

            elif mesh_type == "sphere":
                radius = size[0] if len(size) > 0 else 0.1
                obj = bproc.object.create_primitive(
                    "SPHERE", scale=[radius, radius, radius], location=position
                )

            elif mesh_type == "cylinder":
                radius = size[0] if len(size) > 0 else 0.1
                height = size[1] if len(size) > 1 else 0.2
                obj = bproc.object.create_primitive(
                    "CYLINDER", scale=[radius, radius, height], location=position
                )

            elif mesh_type == "plane":
                # 平面用薄的立方体表示
                x_size = size[0] if len(size) > 0 else 1.0
                y_size = size[1] if len(size) > 1 else 1.0
                obj = bproc.object.create_primitive(
                    "CUBE", scale=[x_size, y_size, 0.01], location=position
                )

            elif mesh_type == "capsule":
                # 胶囊体用圆柱体近似
                radius = size[0] if len(size) > 0 else 0.1
                height = size[1] if len(size) > 1 else 0.2
                obj = bproc.object.create_primitive(
                    "CYLINDER", scale=[radius, radius, height], location=position
                )
            else:
                # 未知类型用立方体
                scale = [0.1, 0.1, 0.1]
                if len(size) >= 3:
                    scale = size[:3]
                obj = bproc.object.create_primitive(
                    "CUBE", scale=scale, location=position
                )

            return obj

        except Exception as e:
            print(f"创建基本几何体失败: {e}, 未知类型: {mesh_type}")
            return None

    def _apply_rotation(self, obj, rotation_matrix):
        """应用旋转"""
        try:
            # 将numpy数组转换为mathutils Matrix
            rot_mat = mathutils.Matrix(rotation_matrix)
            euler = rot_mat.to_euler("XYZ")
            obj.set_rotation_euler([euler.x, euler.y, euler.z])
        except Exception as e:
            print(f"应用旋转失败: {e}")

    def _apply_material(self, obj, rgba, name):
        """应用材质和颜色"""
        try:
            # 创建材质
            material = bproc.material.create(name=f"mat_{name}")

            # 设置颜色
            material.set_principled_shader_value("Base Color", rgba)

            # 设置其他属性
            material.set_principled_shader_value("Roughness", 0.7)
            material.set_principled_shader_value("Metallic", 0.1)

            # 应用材质
            obj.replace_materials(material)

        except Exception as e:
            print(f"应用材质失败: {e}")

    def setup_lighting(self):
        """设置光照"""
        # 主光源
        main_light = bproc.types.Light()
        main_light.set_type("SUN")
        main_light.set_location([5, 5, 10])
        main_light.set_rotation_euler([np.radians(45), 0, np.radians(45)])
        main_light.set_energy(3.0)

        # 填充光
        fill_light = bproc.types.Light()
        fill_light.set_type("AREA")
        fill_light.set_location([0, 0, 5])
        fill_light.set_energy(200)

    def set_camera(self, position=[2, 2, 2], target=[0, 0, 0]):
        """设置相机位置"""
        # 计算朝向
        location = np.array(position)
        target = np.array(target)
        direction = target - location

        # 创建旋转矩阵
        import mathutils

        direction = mathutils.Vector(direction).normalized()
        rot_quat = direction.to_track_quat("-Z", "Y")
        rot_mat = rot_quat.to_matrix()

        # 设置相机位姿
        cam_pose = bproc.math.build_transformation_mat(location, rot_mat)
        # bproc.camera.set_camera_poses([])
        bproc.camera.add_camera_pose(cam_pose)

    def render(self, output_dir="./output", frame_name="recreated"):
        """渲染场景"""
        output_path = Path(output_dir)
        output_path.mkdir(parents=True, exist_ok=True)

        # 启用深度输出
        bproc.renderer.enable_depth_output(
            activate_antialiasing=True,
            output_dir=str(output_path),
            file_prefix="depth_",
            output_key="depth",
            antialiasing_distance_max=10.0,
            convert_to_distance=True,
        )

        # 渲染
        data = bproc.renderer.render()

        rgb = data["colors"][0]
        depth = data["depth"][0]

        # 转换深度为毫米
        depth_mm = (depth * 200.0).astype(np.uint16)
        print(f"深度图形状: {depth_mm}")
        depth_mm = np.clip(depth_mm, 0, 2000)

        # 保存
        import imageio

        rgb_path = output_path / f"{frame_name}_rgb.png"
        depth_path = output_path / f"{frame_name}_depth.png"

        imageio.imwrite(str(rgb_path), rgb)
        imageio.imwrite(str(depth_path), depth_mm)

        print(f"渲染完成:")
        print(f"  RGB: {rgb_path}")
        print(f"  深度: {depth_path}")
        print(f"  深度范围: {depth_mm.min()}-{depth_mm.max()}mm")

        return depth_mm, rgb


def recreate_scene_from_mesh_data(mesh_data, output_dir="./output"):
    """
    从网格数据重建场景的简化函数

    Args:
        mesh_data: 从MuJoCo提取的网格信息列表
        output_dir: 输出目录
    """
    try:
        # 创建重建器
        recreator = BlenderProcMeshRecreator()

        # 重建网格
        objects = recreator.recreate_meshes(mesh_data)

        # 设置光照
        recreator.setup_lighting()

        # 设置相机
        recreator.set_camera([3, 3, 2], [0, 0, 0])

        # 渲染
        depth_img, rgb_img = recreator.render(output_dir)

        print(f"场景重建成功! 创建了 {len(objects)} 个对象")

        return recreator, depth_img, rgb_img

    except Exception as e:
        print(f"场景重建失败: {e}")
        import traceback

        traceback.print_exc()
        return None, None, None


def main_import(exported_mesh_data):
    """使用示例"""
    # 假设你已经有了mesh_data
    # 这里是一个示例数据结构
    sample_mesh_data = [
        {
            "mesh_name": "test_box",
            "type": "box",
            "mesh_file": None,
            "position": [0, 0, 0.5],
            "size": [0.2, 0.2, 0.2],
            "rotation_matrix": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            "rgba": [1.0, 0.0, 0.0, 1.0],
        },
        {
            "mesh_name": "test_sphere",
            "type": "sphere",
            "mesh_file": None,
            "position": [1, 0, 0.5],
            "size": [0.15, 0.15, 0.15],
            "rotation_matrix": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            "rgba": [0.0, 1.0, 0.0, 1.0],
        },
    ]

    # 使用你的实际mesh_data替换sample_mesh_data
    recreator, depth, rgb = recreate_scene_from_mesh_data(exported_mesh_data)


if __name__ == "__main__":
    meshes_data = main_export("main.xml")
    if meshes_data:
        main_import(meshes_data)
    else:
        print("没有提取到任何网格数据，请检查XML文件。")
