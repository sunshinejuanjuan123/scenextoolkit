from scipy.spatial.transform import Rotation as R


def get_extrinsics_params_from_matrix(matrix):
    """
    Returns the quaternion from a rotation matrix.
    """
    rotation_matrix = matrix[:3, :3]
    translation = matrix[:3, 3]
    r = R.from_matrix(rotation_matrix)
    return {'quaternion': {'w': r.as_quat()[3], 'x': r.as_quat()[0], 'y': r.as_quat()[1], 'z': r.as_quat()[2]}, \
            'translation': {'x': translation[0], 'y': translation[1], 'z': translation[2]}}


def get_params_from_intrinsic_matrix(intrinsic_matrix):
    """
    Returns the parameters from an intrinsic matrix.
    """
    fx = intrinsic_matrix[0][0]
    cx = intrinsic_matrix[0][2]
    fy = intrinsic_matrix[1][1]
    cy = intrinsic_matrix[1][2]
    return {'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy}
