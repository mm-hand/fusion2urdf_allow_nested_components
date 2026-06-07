#Author-syuntoku14, Dheena2k2, Lentin Joseph,
#Description-Generate URDF file from Fusion 360

import adsk, adsk.core, adsk.fusion, traceback
import os
import sys
from .utils import utils
from .core import Link, Joint, Write

"""
# length unit is 'cm' and inertial unit is 'kg/cm^2'
# If there is no 'body' in the root component, maybe the corrdinates are wrong.
"""

# joint effort: 100
# joint velocity: 100
# supports "Revolute", "Rigid" and "Slider" joint types

# I'm not sure how prismatic joint acts if there is no limit in fusion model

def run(context):
    ui = None
    title = 'Fusion 360 -> ROS 2 URDF'
    success_msg = 'Successfully created URDF file'
    msg = success_msg
    save_dir = None

    try:
        # --------------------
        # initialize
        app = adsk.core.Application.get()
        ui = app.userInterface

        product = app.activeProduct
        design = adsk.fusion.Design.cast(product)
        if not design:
            ui.messageBox('No active Fusion design', title)
            return

        root = design.rootComponent  # root component

        # set the names
        robot_name = root.name.split()[0]
        package_name = robot_name + '_description'

        # Show welcome message
        welcome_msg = ("Welcome to the Fusion 'Fusion 360 -> ROS 2 URDF Script' plugin.\n"
                       "\n"
                       "This tool generates a robot_description package with launch files for visualizing your robot in Rviz and spawning the model in Gazebo.\n"
                       "\n"
                       "It has been tested with ROS 2 Jazzy and Gazebo Harmonic, as well as ROS 2 Humble with Gazebo Classic.\n\n"
                       "\n"
                       "Press OK to continue or Cancel to quit.")
        if ui.messageBox(welcome_msg, title, adsk.core.MessageBoxButtonTypes.OKCancelButtonType) != adsk.core.DialogResults.DialogOK:
            return

        # Show folder browse message
        browse_msg = "Press Ok to browse the folder for saving the ROS package, cancel to quit."
        if ui.messageBox(browse_msg, title, adsk.core.MessageBoxButtonTypes.OKCancelButtonType) != adsk.core.DialogResults.DialogOK:
            return

        # Browse folder
        save_dir = utils.file_dialog(ui)
        if save_dir == False:
            ui.messageBox('Fusion 360 -> ROS 2 URDF was canceled', title)
            return 0

        if os.path.basename(os.path.normpath(save_dir)) != package_name:
            save_dir = os.path.join(save_dir, package_name)
        try:
            os.mkdir(save_dir)
        except:
            pass

        # Ask for Gazebo version
        gazebo_msg = "Are you using Gazebo Harmonic? Press Yes for Gazebo Harmonic, No for Gazebo Classic (Legacy)."
        if ui.messageBox(gazebo_msg, title, adsk.core.MessageBoxButtonTypes.YesNoButtonType) == adsk.core.DialogResults.DialogYes:
            #Gazebo Harmonic

            package_dir = os.path.abspath(os.path.dirname(__file__)) + '/package/'

            # --------------------
            # set dictionaries

            # Generate joints_dict. All joints are related to root.
            joints_dict, msg = Joint.make_joints_dict(root, msg)
            if msg != success_msg:
                ui.messageBox(msg, title)
                return 0

            # Generate inertial_dict
            inertial_dict, msg = Link.make_inertial_dict(root, msg)
            if msg != success_msg:
                ui.messageBox(msg, title)
                return 0
            elif not 'base_link' in inertial_dict:
                msg = 'There is no base_link. Please set base_link and run again.'
                ui.messageBox(msg, title)
                return 0

            links_xyz_dict = {}
            occurrence_records = utils.get_occurrence_debug_records(root)

            # --------------------
            # Generate URDF
            Write.write_urdf_sim(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir)
            Write.write_plain_urdf(joints_dict, {}, inertial_dict, package_name, robot_name, save_dir)
            Write.write_materials_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir)
            Write.write_ros2control_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir)
            Write.write_gazebo_sim_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir)
            Write.write_display_launch(package_name, robot_name, save_dir)
            Write.write_gazebo_sim_launch(package_name, robot_name, save_dir)

            # copy over package files
            utils.create_package(package_name, save_dir, package_dir)
            utils.update_setup_py(save_dir, package_name)
            utils.update_setup_cfg(save_dir, package_name)
            utils.update_package_xml(save_dir, package_name)

            # Generate STl files
            copied_occs = utils.copy_occs(root)
            mesh_export_results = utils.export_stl(design, save_dir, copied_occs)
            Write.write_debug_export_graph(root, joints_dict, save_dir, mesh_export_results, occurrence_records)
            Write.write_debug_joint_origin_candidates(joints_dict, save_dir)
            Write.write_debug_joint_origin_trace(joints_dict, links_xyz_dict, save_dir)
            mesh_export_failures = utils.get_mesh_export_failures(mesh_export_results)
            if mesh_export_failures:
                failed_links = '\n'.join([
                    '{}: {}'.format(result.get('link_name'), result.get('error'))
                    for result in mesh_export_failures
                ])
                ui.messageBox('Some mesh files were not exported:\n\n' + failed_links + '\n\nSee debug_export_graph.txt for details.', title)
                return 0

            success_msg = 'Successfully created xacro, plain URDF, and launch file for Gazebo Harmonic'
            ui.messageBox(success_msg, title)

        else:
            #Gazebo Classic
            package_dir = os.path.abspath(os.path.dirname(__file__)) + '/package/'

            # --------------------
            # set dictionaries

            # Generate joints_dict. All joints are related to root.
            joints_dict, msg = Joint.make_joints_dict(root, msg)
            if msg != success_msg:
                ui.messageBox(msg, title)
                return 0

            # Generate inertial_dict
            inertial_dict, msg = Link.make_inertial_dict(root, msg)
            if msg != success_msg:
                ui.messageBox(msg, title)
                return 0
            elif not 'base_link' in inertial_dict:
                msg = 'There is no base_link. Please set base_link and run again.'
                ui.messageBox(msg, title)
                return 0

            links_xyz_dict = {}
            occurrence_records = utils.get_occurrence_debug_records(root)

            # --------------------
            # Generate URDF
            Write.write_urdf(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir)
            Write.write_plain_urdf(joints_dict, {}, inertial_dict, package_name, robot_name, save_dir)
            Write.write_materials_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir)
            Write.write_transmissions_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir)
            Write.write_gazebo_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir)
            Write.write_display_launch(package_name, robot_name, save_dir)
            Write.write_gazebo_launch(package_name, robot_name, save_dir)

            # copy over package files
            utils.create_package(package_name, save_dir, package_dir)
            utils.update_setup_py(save_dir, package_name)
            utils.update_setup_cfg(save_dir, package_name)
            utils.update_package_xml(save_dir, package_name)

            # Generate STl files
            copied_occs = utils.copy_occs(root)
            mesh_export_results = utils.export_stl(design, save_dir, copied_occs)
            Write.write_debug_export_graph(root, joints_dict, save_dir, mesh_export_results, occurrence_records)
            Write.write_debug_joint_origin_candidates(joints_dict, save_dir)
            Write.write_debug_joint_origin_trace(joints_dict, links_xyz_dict, save_dir)
            mesh_export_failures = utils.get_mesh_export_failures(mesh_export_results)
            if mesh_export_failures:
                failed_links = '\n'.join([
                    '{}: {}'.format(result.get('link_name'), result.get('error'))
                    for result in mesh_export_failures
                ])
                ui.messageBox('Some mesh files were not exported:\n\n' + failed_links + '\n\nSee debug_export_graph.txt for details.', title)
                return 0
            success_msg = 'Successfully created xacro, plain URDF, and launch file for Gazebo Classic'
            ui.messageBox(success_msg, title)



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
