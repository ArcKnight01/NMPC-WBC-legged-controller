import numpy as np

def compute_body_error_transform(T_sb : np.ndarray, T_sd : np.ndarray) -> np.ndarray:
    """
    Compute the body-frame error transform.

    Parameters
    ----------
    T_sb : array_like, shape (4, 4)
        Current end-effector pose.
    T_sd : array_like, shape (4, 4)
        Desired end-effector pose.

    Returns
    -------
    ndarray, shape (4, 4)
        Body-frame error transform.
    """
    
    # pseudo-code:
    # T_bd = inverse(T_sb) @ T_sd
    # This maps the current end-effector frame to the desired frame.

    T_sb = np.asarray( T_sb, dtype = float )
    T_sd = np.asarray( T_sd, dtype = float )

    return np.linalg.inv( T_sb ) @ T_sd
