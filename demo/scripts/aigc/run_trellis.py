import os
import random
import sys

input_path = sys.argv[1]
output_path = sys.argv[2]

sys.argv = sys.argv[:1]

from typing import Sequence, Mapping, Any, Union
import torch


def get_value_at_index(obj: Union[Sequence, Mapping], index: int) -> Any:
    """Returns the value at the given index of a sequence or mapping.

    If the object is a sequence (like list or string), returns the value at the given index.
    If the object is a mapping (like a dictionary), returns the value at the index-th key.

    Some return a dictionary, in these cases, we look for the "results" key

    Args:
        obj (Union[Sequence, Mapping]): The object to retrieve the value from.
        index (int): The index of the value to retrieve.

    Returns:
        Any: The value at the given index.

    Raises:
        IndexError: If the index is out of bounds for the object and the object is not a mapping.
    """
    try:
        return obj[index]
    except KeyError:
        return obj["result"][index]


def find_path(name: str, path: str = None) -> str:
    """
    Recursively looks at parent folders starting from the given path until it finds the given name.
    Returns the path as a Path object if found, or None otherwise.
    """
    # If no path is given, use the current working directory
    if path is None:
        path = os.getcwd()

    # Check if the current directory contains the name
    if name in os.listdir(path):
        path_name = os.path.join(path, name)
        print(f"{name} found: {path_name}")
        return path_name

    # Get the parent directory
    parent_directory = os.path.dirname(path)

    # If the parent directory is the same as the current directory, we've reached the root and stop the search
    if parent_directory == path:
        return None

    # Recursively call the function with the parent directory
    return find_path(name, parent_directory)


def add_comfyui_directory_to_sys_path() -> None:
    """
    Add 'ComfyUI' to the sys.path
    """
    comfyui_path = find_path("ComfyUI")
    if comfyui_path is not None and os.path.isdir(comfyui_path):
        sys.path.append(comfyui_path)
        print(f"'{comfyui_path}' added to sys.path")


def add_extra_model_paths() -> None:
    """
    Parse the optional extra_model_paths.yaml file and add the parsed paths to the sys.path.
    """
    try:
        from main import load_extra_path_config
    except ImportError:
        print(
            "Could not import load_extra_path_config from main.py. Looking in utils.extra_config instead."
        )
        from utils.extra_config import load_extra_path_config

    extra_model_paths = find_path("extra_model_paths.yaml")

    if extra_model_paths is not None:
        load_extra_path_config(extra_model_paths)
    else:
        print("Could not find the extra_model_paths config file.")


add_comfyui_directory_to_sys_path()
add_extra_model_paths()


def import_custom_nodes() -> None:
    """Find all custom nodes in the custom_nodes folder and add those node objects to NODE_CLASS_MAPPINGS

    This function sets up a new asyncio event loop, initializes the PromptServer,
    creates a PromptQueue, and initializes the custom nodes.
    """
    import asyncio
    import execution
    from nodes import init_extra_nodes
    import server

    # Creating a new event loop and setting it as the default loop
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)

    # Creating an instance of PromptServer with the loop
    server_instance = server.PromptServer(loop)
    execution.PromptQueue(server_instance)

    # Initializing custom nodes
    init_extra_nodes()


from nodes import NODE_CLASS_MAPPINGS


def main():

    import_custom_nodes()
    with torch.inference_mode():
        comfy3d_load_trellis_structured_3d_latents_models = NODE_CLASS_MAPPINGS[
            "[Comfy3D] Load Trellis Structured 3D Latents Models"
        ]()
        comfy3d_load_trellis_structured_3d_latents_models_9 = comfy3d_load_trellis_structured_3d_latents_models.load_pipe(
            repo_id="/root/ComfyUI/custom_nodes/ComfyUI-3D-Pack/Checkpoints/Diffusers/JeffreyXiang/TRELLIS-image-large"
        )

        loadimagesfromdir_inspire = NODE_CLASS_MAPPINGS["LoadImagesFromDir //Inspire"]()

        comfy3d_orbitposes_jk = NODE_CLASS_MAPPINGS["[Comfy3D] OrbitPoses JK"]()
        comfy3d_orbitposes_jk_65 = comfy3d_orbitposes_jk.get_orbit_poses(
            orbitpose_preset="Custom",
            radius="2.0, 2.0, 2.0, 2.0, 2.0, 2.0",
            elevations="0.0, 90.0, 0.0, 0.0, -90.0, 0.0",
            azimuths="-90.0, 0.0, 180.0, 90.0, 0.0, 0.0",
            centerX="0.0, 0.0, 0.0, 0.0, 0.0, 0.0",
            centerY="0.0, 0.0, 0.0, 0.0, 0.0, 0.0",
            centerZ="0.0, 0.0, 0.0, 0.0, 0.0, 0.0",
        )

        image_make_square = NODE_CLASS_MAPPINGS["Image Make Square"]()
        image_resize = NODE_CLASS_MAPPINGS["Image Resize"]()
        comfy3d_shuffle_images_from_batch = NODE_CLASS_MAPPINGS[
            "[Comfy3D] Shuffle Images from Batch"
        ]()
        image_rembg_remove_background = NODE_CLASS_MAPPINGS[
            "Image Rembg (Remove Background)"
        ]()
        imagetomask = NODE_CLASS_MAPPINGS["ImageToMask"]()
        comfy3d_trellis_structured_3d_latents_models = NODE_CLASS_MAPPINGS[
            "[Comfy3D] Trellis Structured 3D Latents Models"
        ]()
        comfy3d_save_3d_mesh = NODE_CLASS_MAPPINGS["[Comfy3D] Save 3D Mesh"]()
        comfy3d_preview_3dmesh = NODE_CLASS_MAPPINGS["[Comfy3D] Preview 3DMesh"]()
        masktoimage = NODE_CLASS_MAPPINGS["MaskToImage"]()
        comfy3d_save_3dgs = NODE_CLASS_MAPPINGS["[Comfy3D] Save 3DGS"]()
        comfy3d_preview_3dgs = NODE_CLASS_MAPPINGS["[Comfy3D] Preview 3DGS"]()
        comfy3d_gaussian_splatting_orbit_renderer = NODE_CLASS_MAPPINGS[
            "[Comfy3D] Gaussian Splatting Orbit Renderer"
        ]()
        saveimage = NODE_CLASS_MAPPINGS["SaveImage"]()
        saveimage.output_dir = output_path

        for vehicle_name in os.listdir(input_path):
            print(f"running vehicle: {vehicle_name}")
            input_sub_path = os.path.join(input_path, vehicle_name)

            loadimagesfromdir_inspire_48 = loadimagesfromdir_inspire.load_images(
                directory=input_sub_path,
                image_load_cap=0,
                start_index=0,
                load_always=True,
            )

            comfy3d_shuffle_images_from_batch_52 = (
                comfy3d_shuffle_images_from_batch.shuffle(
                    batch_size=20,
                    reference_image=get_value_at_index(loadimagesfromdir_inspire_48, 0),
                )
            )

            image_make_square_60 = image_make_square.square(
                padding_mode="constant",
                constant_fill=0,
                images=get_value_at_index(comfy3d_shuffle_images_from_batch_52, 0),
            )

            image_resize_61 = image_resize.image_rescale(
                mode="resize",
                supersample="true",
                resampling="lanczos",
                rescale_factor=2,
                resize_width=1024,
                resize_height=1024,
                image=get_value_at_index(image_make_square_60, 0),
            )

            image_rembg_remove_background_40 = (
                image_rembg_remove_background.image_rembg(
                    transparency=True,
                    model="u2net",
                    post_processing=False,
                    only_mask=True,
                    alpha_matting=False,
                    alpha_matting_foreground_threshold=240,
                    alpha_matting_background_threshold=10,
                    alpha_matting_erode_size=10,
                    background_color="none",
                    images=get_value_at_index(image_resize_61, 0),
                )
            )

            imagetomask_29 = imagetomask.image_to_mask(
                channel="red",
                image=get_value_at_index(image_rembg_remove_background_40, 0),
            )

            comfy3d_trellis_structured_3d_latents_models_39 = (
                comfy3d_trellis_structured_3d_latents_models.run_model(
                    seed=random.randint(1, 2**64),
                    sparse_structure_guidance_scale=7.5,
                    sparse_structure_sample_steps=20,
                    structured_latent_guidance_scale=3,
                    structured_latent_sample_steps=20,
                    trellis_pipe=get_value_at_index(
                        comfy3d_load_trellis_structured_3d_latents_models_9, 0
                    ),
                    reference_image=get_value_at_index(
                        image_resize_61, 0
                    ),
                    reference_mask=get_value_at_index(imagetomask_29, 0),
                )
            )

            comfy3d_save_3d_mesh_12 = comfy3d_save_3d_mesh.save_mesh(
                save_path=os.path.join(output_path, os.path.basename(input_path), vehicle_name, f"vehicle_{vehicle_name}.glb"),
                mesh=get_value_at_index(
                    comfy3d_trellis_structured_3d_latents_models_39, 0
                ),
            )

            # comfy3d_preview_3dmesh_13 = comfy3d_preview_3dmesh.preview_mesh(
            #     mesh_file_path=get_value_at_index(comfy3d_save_3d_mesh_12, 0)
            # )

            # masktoimage_26 = masktoimage.mask_to_image(
            #     mask=get_value_at_index(imagetomask_29, 0)
            # )

            # comfy3d_save_3dgs_54 = comfy3d_save_3dgs.save_gs(
            #     save_path=os.path.join(output_path, os.path.basename(input_path), vehicle_name, f"vehicle_{vehicle_name}.ply"),
            #     gs_ply=get_value_at_index(
            #         comfy3d_trellis_structured_3d_latents_models_39, 1
            #     ),
            # )

            # comfy3d_preview_3dgs_55 = comfy3d_preview_3dgs.preview_gs(
            #     gs_file_path=get_value_at_index(comfy3d_save_3dgs_54, 0)
            # )

            comfy3d_gaussian_splatting_orbit_renderer_62 = (
                comfy3d_gaussian_splatting_orbit_renderer.render_gs(
                    render_image_width=1024,
                    render_image_height=1024,
                    render_orbit_camera_fovy=49.1,
                    render_background_color_r=0,
                    render_background_color_g=0,
                    render_background_color_b=0,
                    gs_ply=get_value_at_index(
                        comfy3d_trellis_structured_3d_latents_models_39, 1
                    ),
                    render_orbit_camera_poses=get_value_at_index(
                        comfy3d_orbitposes_jk_65, 0
                    ),
                )
            )

            saveimage_64 = saveimage.save_images(
                filename_prefix=os.path.join(output_path, os.path.basename(input_path), vehicle_name, "ORBIT_"),
                images=get_value_at_index(
                    comfy3d_gaussian_splatting_orbit_renderer_62, 0
                ),
            )


if __name__ == "__main__":
    main()
