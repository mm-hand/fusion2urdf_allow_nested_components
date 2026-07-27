#Author-syuntoku14, Dheena2k2, Lentin Joseph
#Description-Generate a pure URDF file from Fusion 360

import adsk, adsk.core, adsk.fusion, traceback
import os
from .utils import utils
from .core import Link, Joint, Write, Collision


def run(context):
    ui = None
    title = 'Fusion 360 -> URDF'
    success_msg = 'Successfully created URDF file'
    msg = success_msg
    save_dir = None
    design = None
    joint_position_states = []

    try:
        app = adsk.core.Application.get()
        ui = app.userInterface

        product = app.activeProduct
        design = adsk.fusion.Design.cast(product)
        if not design:
            ui.messageBox('No active Fusion design', title)
            return

        root = design.rootComponent
        robot_name = root.name.split()[0]
        package_name = robot_name + '_description'

        welcome_msg = (
            "Welcome to the Fusion 360 -> URDF exporter.\n\n"
            "This tool exports a pure URDF file, assembly-positioned STL meshes, and debug files.\n"
            "It does not generate xacro, Gazebo, or ROS 2 package files.\n\n"
            "Press OK to continue or Cancel to quit."
        )
        if ui.messageBox(welcome_msg, title, adsk.core.MessageBoxButtonTypes.OKCancelButtonType) != adsk.core.DialogResults.DialogOK:
            return

        browse_msg = "Press OK to choose the export folder, or Cancel to quit."
        if ui.messageBox(browse_msg, title, adsk.core.MessageBoxButtonTypes.OKCancelButtonType) != adsk.core.DialogResults.DialogOK:
            return

        save_dir = utils.file_dialog(ui)
        if save_dir == False:
            ui.messageBox('Fusion 360 -> URDF export was canceled', title)
            return 0

        if os.path.basename(os.path.normpath(save_dir)) != package_name:
            save_dir = os.path.join(save_dir, package_name)
        try:
            os.mkdir(save_dir)
        except:
            pass

        joint_position_states = utils.zero_joint_positions(root)
        try:
            design.computeAll()
            adsk.doEvents()
        except:
            pass

        Write.write_debug_fusion_relationships(root, save_dir)

        links_dict, msg = Link.make_links_dict(root, msg)
        if msg != success_msg:
            ui.messageBox(msg, title)
            return 0

        joints_dict, msg = Joint.make_joints_dict(root, msg, links_dict)
        if msg != success_msg:
            ui.messageBox(msg, title)
            return 0

        links_dict, msg = Link.populate_link_geometry(links_dict, msg)
        if msg != success_msg:
            ui.messageBox(msg, title)
            return 0

        copied_occs = utils.copy_occs(root)
        mesh_export_results = utils.export_stl(design, save_dir, copied_occs)

        mesh_export_failures = utils.get_mesh_export_failures(mesh_export_results)
        if mesh_export_failures:
            Write.write_debug_export_graph(root, links_dict, joints_dict, save_dir, mesh_export_results)
            Write.write_debug_joint_origin_candidates(joints_dict, save_dir)
            Write.write_debug_joint_origin_trace(joints_dict, links_dict, save_dir)
            failed_links = '\n'.join([
                '{}: {}'.format(result.get('link_name'), result.get('error'))
                for result in mesh_export_failures
            ])
            ui.messageBox('Some mesh files were not exported:\n\n' + failed_links + '\n\nSee debug_export_graph.txt for details.', title)
            return 0

        collision_rows = Collision.populate_collision_primitives(links_dict, save_dir, joints_dict)
        urdf_path = Write.write_plain_urdf(joints_dict, links_dict, package_name, robot_name, save_dir)
        Write.write_debug_export_graph(root, links_dict, joints_dict, save_dir, mesh_export_results)
        Write.write_debug_joint_origin_candidates(joints_dict, save_dir)
        Write.write_debug_joint_origin_trace(joints_dict, links_dict, save_dir)
        Collision.write_debug_collision_primitives(collision_rows, save_dir)

        ui.messageBox('Successfully created URDF:\n{}'.format(urdf_path), title)

    except Exception as e:
        trace_text = traceback.format_exc()
        if save_dir:
            try:
                with open(os.path.join(save_dir, 'export_error_traceback.txt'), mode='w') as f:
                    f.write(trace_text)
            except:
                pass
        if ui:
            error_msg = 'Failed:\n{}'.format(str(e))
            if save_dir:
                error_msg += '\n\nSee export_error_traceback.txt in the export folder for details.'
            ui.messageBox(error_msg, title)
    finally:
        utils.restore_joint_positions(joint_position_states)
        if design:
            try:
                design.computeAll()
                adsk.doEvents()
            except:
                pass
