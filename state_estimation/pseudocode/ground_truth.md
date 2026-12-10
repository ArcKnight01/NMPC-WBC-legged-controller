# ground_truth

[`ground_truth.py`](../state_estimation/ground_truth.py)

## 1. Compose a child pose with its parent's world pose

$$
\mathbf p_{WC} = \mathbf p_{WP} + \mathbf R_{WP}\,\mathbf p_{PC}
$$

$$
\mathbf R_{WC} = \mathbf R_{WP}\,\mathbf R_{PC}
$$

- Inputs: $\mathbf p_{WP} \in \mathbb R^3$ (m), parent position in the world; $\mathbf R_{WP} \in SO(3)$, parent orientation; $\mathbf p_{PC} \in \mathbb R^3$ (m), child position in the parent frame; $\mathbf R_{PC} \in SO(3)$, child orientation relative to the parent.
- Outputs: $\mathbf p_{WC} \in \mathbb R^3$ (m), child position in the world; $\mathbf R_{WC} \in SO(3)$, child orientation in the world.

<!-- CODE state_estimation/ground_truth.py compute_composed_pose -->

```python
def compute_composed_pose( parent_position : np.ndarray, parent_rotation : np.ndarray,
                           child_position  : np.ndarray, child_rotation  : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compose a child pose given relative to its parent with the parent's world pose.

    Parameters
    ----------
    parent_position : array_like, shape (3,)
        Parent position, world frame.
    parent_rotation : array_like, shape (3, 3)
        R_world_parent.
    child_position : array_like, shape (3,)
        Child position, parent frame.
    child_rotation : array_like, shape (3, 3)
        R_parent_child.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        Child position (3,) and R_world_child (3, 3).
    """


    # pseudo-code:
    # p = p_parent + R_parent p_child ; R = R_parent R_child


    return parent_position + parent_rotation @ child_position, parent_rotation @ child_rotation
```

This is the product of homogeneous transforms $\mathbf T_{WC} = \mathbf T_{WP}\mathbf T_{PC}$ written out in position and rotation.

## 2. Get the base world pose from Gazebo pose entities

$$
\mathbf R_{WM} = \mathbf R(\mathbf Q_{WM})
$$

$$
(\mathbf p, \mathbf R) = \operatorname{compose}\big(\mathbf p_{WM}, \mathbf R_{WM}, \mathbf p_{MB}, \mathbf R(\mathbf Q_{MB})\big)
$$

$$
(\mathbf p, \mathbf R) = (\mathbf p_{WM}, \mathbf R_{WM})
$$

The second line applies when the link entry exists, the third when it does not, and the result is none when the model entry is absent.

- Inputs: Entities, map name $\mapsto$ (position (3,) in m, quaternion $(w, x, y, z)$ (4,)); $\mathbf p_{WM}, \mathbf Q_{WM}$, pose of model $M$ (`robot`) in the Gazebo world; $\mathbf p_{MB}, \mathbf Q_{MB}$, pose of link $B$ (`base`) relative to the model.
- Outputs: $\mathbf p \in \mathbb R^3$ (m), base position in the Gazebo world; $\mathbf R = \mathbf R_{WB} \in SO(3)$, base orientation; or none if the model is absent.

<!-- CODE state_estimation/ground_truth.py get_base_pose_from_entities -->

```python
def get_base_pose_from_entities( entities : dict, model_name : str = "robot", link_name : str = BASE_LINK ) -> tuple[ np.ndarray, np.ndarray ] | None:
    """
    Get the base link's world pose out of a Gazebo Pose_V-like dictionary.

    Parameters
    ----------
    entities : dict
        name -> (position (3,), quaternion wxyz (4,)). In Gazebo's pose
        messages the model pose is in the world frame and link poses are
        relative to their model.
    model_name, link_name : str
        Model and link to report.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ] | None
        (p_world_base, R_world_base), or None if the model is absent. If the
        link is absent the model pose is used (the Go2's base link is the
        model's canonical link at identity).
    """


    # pseudo-code:
    # if model absent: None ; if link absent: model pose
    # else: compose( model pose, link pose )


    if model_name not in entities:
        return None
    model_p, model_q = entities[ model_name ]
    model_r          = compute_rotation_from_quaternion( model_q )
    if link_name not in entities:
        return np.asarray( model_p, dtype = float ), model_r


    link_p, link_q = entities[ link_name ]


    return compute_composed_pose( np.asarray( model_p, float ), model_r, np.asarray( link_p, float ),
                                  compute_rotation_from_quaternion( link_q ) )
```

Link poses in `Pose_V` are taken as relative to their model, which was checked only for the Go2 in `empty.sdf`, where the `base` entry is the identity (REPORT.md, Phase 2).

## 3. Difference three poses into the middle sample's twist

**Analytical (continuous).**

$$
\mathbf v = \dot{\mathbf p}
$$

$$
[{}^{B}\boldsymbol\omega]_\times = \mathbf R^\top\dot{\mathbf R}
$$

**Discrete (as computed, central difference over samples $k-1$ and $k+1$).**

$$
\Delta t = t_{k+1} - t_{k-1}
$$

$$
\mathbf v_k = \frac{\mathbf p_{k+1} - \mathbf p_{k-1}}{\Delta t}
$$

$$
{}^{B}\mathbf v_k = \mathbf R_k^\top\mathbf v_k
$$

$$
{}^{B}\boldsymbol\omega_k = \frac{\mathrm{Log}\big(\mathbf R_{k-1}^\top\mathbf R_{k+1}\big)}{\Delta t}
$$

- Inputs: $(t_{k-1}, \mathbf p_{k-1}, \mathbf R_{k-1})$, $(t_k, \mathbf p_k, \mathbf R_k)$, $(t_{k+1}, \mathbf p_{k+1}, \mathbf R_{k+1})$, three consecutive pose samples, stamps in s, positions in m in the world frame, $\mathbf R = \mathbf R_{WB}$.
- Outputs: Ground-truth sample at $t_k$: $\mathbf p_k$ (m); $\mathbf R_k$; $\mathbf v_k$ (m/s), world frame; ${}^{B}\mathbf v_k$ (m/s), base frame; ${}^{B}\boldsymbol\omega_k$ (rad/s), base axes.

<!-- CODE state_estimation/ground_truth.py compute_central_difference_sample -->

```python
def compute_central_difference_sample( previous : PoseSample, current : PoseSample, following : PoseSample ) -> GroundTruthSample:
    """
    Compute the ground-truth twist at the middle of three pose samples.

    Parameters
    ----------
    previous, current, following : PoseSample
        Consecutive samples k-1, k, k+1.

    Returns
    -------
    GroundTruthSample
        Pose of sample k with central-difference velocities.
    """


    # pseudo-code:
    # dt = t_{k+1} - t_{k-1} ; v = dp / dt ; w_body = Log(R_{k-1}^T R_{k+1}) / dt


    dt                    = following.time - previous.time
    velocity_world        = ( following.position - previous.position ) / dt
    angular_velocity_body = compute_so3_log( previous.rotation.T @ following.rotation ) / dt


    return GroundTruthSample( time                  = current.time,
                              position              = current.position,
                              rotation              = current.rotation,
                              velocity_world        = velocity_world,
                              velocity_body         = current.rotation.T @ velocity_world,
                              angular_velocity_body = angular_velocity_body )
```

At the 60 Hz Gazebo pose rate the difference spans about 33 ms, so motion above about 15 Hz is smoothed out (REPORT.md, Phase 2).

## 4. Create an empty three-sample window

$$
\mathcal W \leftarrow \emptyset
$$

$$
(\Delta t_{\min},\ \Delta t_{\mathrm{gap}}) \leftarrow (\texttt{min\_dt},\ \texttt{max\_gap})
$$

- Inputs: $\Delta t_{\min}$ (s), stamp spacing below which a sample counts as a duplicate, default $10^{-6}$; $\Delta t_{\mathrm{gap}}$ (s), gap above which the window restarts, default 0.2.
- Outputs: $\mathcal W$, empty window holding at most 3 pose samples; the stored thresholds.

<!-- CODE state_estimation/ground_truth.py GroundTruthDifferentiator.__init__ -->

```python
def __init__( self, min_dt : float = 1e-6, max_gap : float = 0.2 ) -> None:
    """
    Create an empty three-sample window.

    Parameters
    ----------
    min_dt : float
        Samples closer than this to the previous one (duplicates) are ignored, s.
    max_gap : float
        A gap larger than this between samples restarts the window, s.
    """


    # pseudo-code:
    # window = empty, at most WINDOW_SIZE samples ; store min_dt and max_gap


    self.__window  = deque( maxlen = WINDOW_SIZE )
    self.__min_dt  = min_dt
    self.__max_gap = max_gap
```

The window is a bounded deque, so appending a fourth sample drops the oldest.

## 5. Add a pose and difference the window

$$
g = t - t_{\mathrm{last}}
$$

$$
\mathcal W \leftarrow \begin{cases} \mathcal W & g < \Delta t_{\min} \\ (x) & g > \Delta t_{\mathrm{gap}} \\ \text{last 3 of } (\mathcal W, x) & \text{otherwise} \end{cases}
$$

$$
y = \operatorname{CD}(\mathcal W)
$$

Here $y$ is returned only when $|\mathcal W| = 3$ and the sample was not a duplicate, with $\operatorname{CD}$ the central difference of block 3.

- Inputs: $x = (t, \mathbf p, \mathbf R)$, new pose sample, s, m, $\mathbf R_{WB}$; $t_{\mathrm{last}}$ (s), stamp of the newest sample in $\mathcal W$; $\Delta t_{\min}, \Delta t_{\mathrm{gap}}$ (s), from block 4.
- Outputs: $y$, ground-truth sample for the middle pose of $\mathcal W$ (block 3), or none while the window fills or for a duplicate stamp; the updated window $\mathcal W$.

<!-- CODE state_estimation/ground_truth.py GroundTruthDifferentiator.update_with_pose -->

```python
def update_with_pose( self, sample : PoseSample ) -> GroundTruthSample | None:
    """
    Add a pose and return the sample for the middle pose once three are available.

    Parameters
    ----------
    sample : PoseSample
        New pose.

    Returns
    -------
    GroundTruthSample | None
        Central-difference sample for the middle pose, or None while the
        window is filling or for a duplicate stamp.
    """


    # pseudo-code:
    # gap = t - t_last ; ignore if gap < min_dt ; restart window if gap > max_gap
    # once 3 samples: central difference of the window


    if self.__window:
        gap = sample.time - self.__window[ -1 ].time
        if gap < self.__min_dt:
            return None
        if gap > self.__max_gap:
            self.__window.clear()
    self.__window.append( sample )
    if len( self.__window ) < WINDOW_SIZE:
        return None


    return compute_central_difference_sample( *self.__window )
```

Each output is one pose period late but carries the middle stamp $t_k$, so evaluation on stamps is unaffected.

## Sources

- Go2 equation reference, 00_foundations/01_notation_and_frames.md (frames, $\mathbf R_{WB}$, Exp and Log on $SO(3)$, rotation error).
- Gazebo Harmonic, `gz.msgs.Pose_V` on `/world/<world>/dynamic_pose/info`, Gazebo Messages API, https://gazebosim.org/api/msgs/10/
- [REPORT.md](../REPORT.md), section "Phase 2: ground truth while walking" (method, validation and limits).
- [ground_truth_node](ground_truth_node.md), the ROS node that feeds this differentiator.

## Notes

- The truth is in the Gazebo world frame, not the estimator's odom frame; [evaluation](evaluation.md) block 5 aligns the two.
- Gazebo repeats bit-identical poses with new stamps while the robot is still, so the twist is then exactly zero.
