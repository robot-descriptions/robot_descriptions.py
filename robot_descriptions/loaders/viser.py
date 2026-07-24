# SPDX-License-Identifier: Apache-2.0

"""Load and visualize robot descriptions in viser."""

import os
import threading
from importlib import import_module
from types import ModuleType
from typing import Any, Callable, Optional
from xml.etree import ElementTree

import numpy as np

try:
    import viser
    from viser.extras import ViserUrdf
except ModuleNotFoundError as e:
    raise ModuleNotFoundError(
        "This feature requires 'viser', "
        "which can be installed by `pip install viser`"
    ) from e

from .._xacro import get_srdf_path, has_description_path
from .yourdfpy import load_robot_description as _load_yourdfpy


def _import_urdf_module(
    description_name: str, commit: Optional[str]
) -> ModuleType:
    if commit is not None:  # technical debt, see #31
        os.environ["ROBOT_DESCRIPTION_COMMIT"] = commit
    module = import_module(f"robot_descriptions.{description_name}")
    if commit is not None:
        os.environ.pop("ROBOT_DESCRIPTION_COMMIT", None)
    if not has_description_path(module, "urdf"):
        raise ValueError(f"{description_name} is not a URDF/Xacro description")
    return module


def _add_robot(
    server: "viser.ViserServer",
    description_name: str,
    commit: Optional[str],
    xacro_args: Optional[dict[str, str]],
    load_meshes: bool,
    load_collision_meshes: bool,
    **kwargs,
) -> tuple[Any, ViserUrdf]:
    """Load a URDF description and add it to a viser scene.

    Returns:
        The yourdfpy model and the viser robot built from it.
    """
    urdf = _load_yourdfpy(
        description_name,
        commit=commit,
        xacro_args=xacro_args,
        load_meshes=load_meshes,
        build_scene_graph=load_meshes,
        load_collision_meshes=load_collision_meshes,
        build_collision_scene_graph=load_collision_meshes,
    )
    viser_urdf = ViserUrdf(
        server,
        urdf_or_path=urdf,
        load_meshes=load_meshes,
        load_collision_meshes=load_collision_meshes,
        **kwargs,
    )
    return urdf, viser_urdf


def load_robot_description(
    description_name: str,
    server: "viser.ViserServer",
    commit: Optional[str] = None,
    xacro_args: Optional[dict[str, str]] = None,
    *,
    load_meshes: bool = True,
    load_collision_meshes: bool = False,
    **kwargs,
) -> ViserUrdf:
    """Load a robot description in viser.

    Args:
        description_name: Name of the robot description.
        server: Viser server, or client handle, to add the robot to.
        commit: If specified, check out that commit from the cloned robot
            description repository.
        xacro_args: Optional Xacro arguments overriding the module defaults
            when loading a Xacro-backed description.
        load_meshes: Whether to load the meshes for the visual elements.
        load_collision_meshes: Whether to load the meshes for the collision
            elements.
        kwargs: arguments passed to the viser.extras.ViserUrdf constructor,
            including:
            root_node_name: Scene node under which to add the robot.
            scale: Scale factor applied to the robot.
            mesh_color_override: Color for all visual meshes.
            collision_mesh_color_override: Color for all collision meshes.

    Returns:
        Robot in the viser scene, which can be posed by `update_cfg`.
    """
    _import_urdf_module(description_name, commit)
    _, viser_urdf = _add_robot(
        server,
        description_name,
        commit,
        xacro_args,
        load_meshes,
        load_collision_meshes,
        **kwargs,
    )
    return viser_urdf


def _format_items(items: list[str]) -> str:
    if not items:
        return "_None_"
    return "\n".join(f"- `{item}`" for item in items)


def _count_label(count: int, singular: str) -> str:
    return f"{count} {singular if count == 1 else singular + 's'}"


def _srdf_summary(srdf_root: ElementTree.Element) -> str:
    """One-line summary of an SRDF, omitting element types it lacks."""
    sphere_count = sum(
        len(entry.findall("sphere"))
        for entry in srdf_root.findall("link_sphere_approximation")
    )
    counts = [
        (len(srdf_root.findall("group")), "group"),
        (len(srdf_root.findall("group_state")), "group state"),
        (len(srdf_root.findall("end_effector")), "end effector"),
        (len(srdf_root.findall("virtual_joint")), "virtual joint"),
        (len(srdf_root.findall("passive_joint")), "passive joint"),
        (len(srdf_root.findall("disable_collisions")), "disabled pair"),
        (sphere_count, "collision sphere"),
    ]
    parts = [f"`{srdf_root.get('name', 'unknown')}`"]
    parts.extend(
        _count_label(count, label) for count, label in counts if count
    )
    return " · ".join(parts)


def _group_details(
    group: ElementTree.Element,
    end_effectors: list[ElementTree.Element] | None = None,
) -> str:
    """Describe a planning group, listing only its non-empty sections.

    Args:
        group: SRDF ``group`` element.
        end_effectors: SRDF ``end_effector`` elements whose ``group`` is this
            group.
    """
    sections = [
        (
            "Chains",
            [
                f"{chain.get('base_link', '')} -> {chain.get('tip_link', '')}"
                for chain in group.findall("chain")
            ],
        ),
        (
            "Joints",
            [joint.get("name", "") for joint in group.findall("joint")],
        ),
        ("Links", [link.get("name", "") for link in group.findall("link")]),
        (
            "Subgroups",
            [subgroup.get("name", "") for subgroup in group.findall("group")],
        ),
        (
            "End effectors",
            [
                f"{effector.get('name', '')} "
                f"(on {effector.get('parent_link', '')})"
                for effector in end_effectors or []
            ],
        ),
    ]
    details = [
        f"{title}:\n{_format_items(items)}"
        for title, items in sections
        if items
    ]
    return "\n\n".join(details) if details else "_Empty group_"


def _disabled_collision_details(srdf_root: ElementTree.Element) -> str:
    pairs_by_reason: dict[str, list[str]] = {}
    for pair in srdf_root.findall("disable_collisions"):
        link1 = pair.get("link1", "")
        link2 = pair.get("link2", "")
        reason = pair.get("reason", "unspecified")
        pairs_by_reason.setdefault(reason, []).append(f"`{link1}` - `{link2}`")

    if not pairs_by_reason:
        return "_None_"

    lines: list[str] = []
    for reason in sorted(pairs_by_reason):
        if lines:
            lines.append("")
        lines.append(f"{reason}")
        lines.extend(f"- {pair}" for pair in pairs_by_reason[reason])
    return "\n".join(lines)


def _disabled_collision_label(pair: ElementTree.Element) -> str:
    link1 = pair.get("link1", "")
    link2 = pair.get("link2", "")
    return f"{link1} <-> {link2}"


def _group_state_label(state: ElementTree.Element) -> str:
    return state.get("name", "")


def _link_transform(urdf: Any, link_name: str) -> np.ndarray | None:
    scene = urdf.scene or urdf.collision_scene
    if scene is None or link_name not in urdf.link_map:
        return None
    try:
        transform, _ = scene.graph.get(frame_to=link_name)
    except Exception:
        return None
    return np.asarray(transform, dtype=float)


def _parse_link_sphere_approximations(
    srdf_root: ElementTree.Element,
) -> list[tuple[str, np.ndarray, float]]:
    """Parse ``link_sphere_approximation`` entries from an SRDF.

    Returns:
        List of ``(link_name, center, radius)`` tuples, where ``center`` is in
        the link's local frame.
    """
    spheres: list[tuple[str, np.ndarray, float]] = []
    for entry in srdf_root.findall("link_sphere_approximation"):
        link_name = entry.get("link", "")
        if not link_name:
            continue
        for sphere in entry.findall("sphere"):
            center_str = sphere.get("center", "0 0 0")
            radius_str = sphere.get("radius", "0")
            try:
                center = np.array(
                    [float(v) for v in center_str.split()], dtype=float
                )
                radius = float(radius_str)
            except ValueError:
                continue
            if center.shape != (3,) or radius <= 0.0:
                continue
            spheres.append((link_name, center, radius))
    return spheres


def _viser_frame_path(scene: Any, frame_name: str, root_node_name: str) -> str:
    frames = []
    while frame_name != scene.graph.base_frame:
        frames.append(frame_name)
        frame_name = scene.graph.transforms.parents[frame_name]
    if root_node_name != "/":
        frames.append(root_node_name)
    return "/".join(frames[::-1])


def _collision_mesh_handles(
    server: Any,
    urdf: Any,
    link_name: str,
) -> list[Any]:
    scene = urdf.collision_scene
    if scene is None:
        return []
    handles = []
    for geometry_name in scene.geometry:
        parent = scene.graph.transforms.parents.get(geometry_name)
        if parent != link_name:
            continue
        path = _viser_frame_path(scene, geometry_name, "/robot/collision")
        handle = server.scene.get_handle_by_name(path)
        if handle is not None:
            handles.append(handle)
    return handles


def _state_configuration(
    state: ElementTree.Element,
    joint_names: tuple[str, ...],
    current_config: np.ndarray,
) -> np.ndarray:
    joint_index = {name: i for i, name in enumerate(joint_names)}
    config = current_config.copy()
    for joint in state.findall("joint"):
        name = joint.get("name")
        value = joint.get("value")
        if name not in joint_index or value is None:
            continue
        values = value.split()
        if len(values) != 1:
            continue
        config[joint_index[name]] = float(values[0])
    return config


_COLLISION_GHOST_COLOR = (26, 115, 255)
_COLLISION_GHOST_OPACITY = 0.35
_PAIR_HIGHLIGHT_COLOR = (255, 220, 0)
_PAIR_HIGHLIGHT_OPACITY = 0.9
_COLLISION_SPHERE_COLOR = (102, 153, 255)
_COLLISION_SPHERE_OPACITY = 0.35


_NO_GROUP_STATES = "(no group states)"


def _add_group_controls(
    server: Any,
    srdf_root: ElementTree.Element,
    joint_names: tuple[str, ...],
    slider_handles: list[Any],
    apply_config: Any,
) -> tuple[Any, Any, Any]:
    """Add a group selector with its group states and contents.

    The group state dropdown and apply button are always shown, and disabled
    when the selected group has no group state.

    Returns:
        Handles of the group dropdown, group state dropdown and apply button.
    """
    group_by_name = {
        group.get("name", ""): group for group in srdf_root.findall("group")
    }
    states_by_group: dict[str, dict[str, ElementTree.Element]] = {}
    for state in srdf_root.findall("group_state"):
        states_by_group.setdefault(state.get("group", ""), {})[
            _group_state_label(state)
        ] = state
    end_effectors_by_group: dict[str, list[ElementTree.Element]] = {}
    for effector in srdf_root.findall("end_effector"):
        end_effectors_by_group.setdefault(
            effector.get("group", ""), []
        ).append(effector)

    # Group states may refer to groups that the SRDF does not define.
    group_names = list(group_by_name)
    group_names += [
        name for name in states_by_group if name not in group_by_name
    ]

    group_dropdown = server.gui.add_dropdown(
        "Group",
        tuple(group_names),
        initial_value=group_names[0],
    )
    state_dropdown = server.gui.add_dropdown(
        "Group State",
        (_NO_GROUP_STATES,),
        initial_value=_NO_GROUP_STATES,
    )
    apply_button = server.gui.add_button("Apply Group State")
    contents = server.gui.add_markdown("")

    def refresh() -> None:
        group_name = group_dropdown.value
        state_labels = tuple(states_by_group.get(group_name, {}))
        has_states = bool(state_labels)
        options = state_labels if has_states else (_NO_GROUP_STATES,)
        state_dropdown.options = options
        state_dropdown.value = options[0]
        state_dropdown.disabled = not has_states
        apply_button.disabled = not has_states
        group = group_by_name.get(group_name)
        contents.content = (
            _group_details(group, end_effectors_by_group.get(group_name))
            if group is not None
            else "_Group not defined in SRDF_"
        )

    @group_dropdown.on_update
    def _(_event) -> None:
        refresh()

    @apply_button.on_click
    def _(_event) -> None:
        states = states_by_group.get(group_dropdown.value, {})
        if state_dropdown.value not in states:
            return
        config = _state_configuration(
            states[state_dropdown.value],
            joint_names,
            np.array([slider.value for slider in slider_handles]),
        )
        for slider, value in zip(slider_handles, config):
            slider.value = float(value)
        apply_config(config)

    refresh()
    return group_dropdown, state_dropdown, apply_button


def _add_srdf_gui(
    server: Any,
    srdf_root: ElementTree.Element,
    urdf: Any,
    joint_names: tuple[str, ...],
    slider_handles: list[Any],
    apply_config: Any,
    update_callbacks: list[Any],
    set_pair_focus: Any,
) -> None:
    disabled_collisions = srdf_root.findall("disable_collisions")
    sphere_entries = _parse_link_sphere_approximations(srdf_root)

    with server.gui.add_folder("SRDF"):
        server.gui.add_markdown(_srdf_summary(srdf_root))

        if srdf_root.findall("group") or srdf_root.findall("group_state"):
            with server.gui.add_folder("Groups"):
                _add_group_controls(
                    server,
                    srdf_root,
                    joint_names,
                    slider_handles,
                    apply_config,
                )

        if sphere_entries:
            _add_collision_sphere_controls(
                server, urdf, sphere_entries, update_callbacks
            )

        if disabled_collisions:
            with server.gui.add_folder(
                f"Disabled Collisions ({len(disabled_collisions)})",
                expand_by_default=False,
            ):
                _add_pair_highlight_controls(
                    server,
                    urdf,
                    disabled_collisions,
                    update_callbacks,
                    set_pair_focus,
                )
                with server.gui.add_folder(
                    "All Pairs", expand_by_default=False
                ):
                    server.gui.add_markdown(
                        _disabled_collision_details(srdf_root)
                    )


def _add_collision_sphere_controls(
    server: Any,
    urdf: Any,
    sphere_entries: list[tuple[str, np.ndarray, float]],
    update_callbacks: list[Any],
) -> None:
    show_spheres = server.gui.add_checkbox(
        "Show Collision Spheres",
        initial_value=False,
    )
    handles: list[Any] = []

    def world_position(
        link_name: str, center: np.ndarray
    ) -> np.ndarray | None:
        transform = _link_transform(urdf, link_name)
        if transform is None:
            return None
        homogeneous = np.array(
            [center[0], center[1], center[2], 1.0], dtype=float
        )
        return (transform @ homogeneous)[:3]

    def create_handles() -> None:
        for i, (link_name, center, radius) in enumerate(sphere_entries):
            pos = world_position(link_name, center)
            if pos is None:
                handles.append(None)
                continue
            handle = server.scene.add_icosphere(
                f"/robot/srdf_collision_spheres/sphere_{i}",
                radius=float(radius),
                color=_COLLISION_SPHERE_COLOR,
                opacity=_COLLISION_SPHERE_OPACITY,
                position=tuple(float(v) for v in pos),
            )
            handles.append(handle)

    def refresh_positions() -> None:
        if not show_spheres.value or not handles:
            return
        for handle, (link_name, center, _radius) in zip(
            handles, sphere_entries
        ):
            if handle is None:
                continue
            pos = world_position(link_name, center)
            if pos is None:
                continue
            handle.position = tuple(float(v) for v in pos)

    @show_spheres.on_update
    def _(_event) -> None:
        if show_spheres.value:
            if not handles:
                create_handles()
            for handle in handles:
                if handle is not None:
                    handle.visible = True
        else:
            for handle in handles:
                if handle is not None:
                    handle.visible = False

    update_callbacks.append(refresh_positions)


def _add_pair_highlight_controls(
    server: Any,
    urdf: Any,
    disabled_collisions: list[ElementTree.Element],
    update_callbacks: list[Any],
    set_pair_focus: Any,
) -> None:
    labels = ("None",) + tuple(
        _disabled_collision_label(pair) for pair in disabled_collisions
    )
    pair_by_label = dict(zip(labels[1:], disabled_collisions))
    pair_dropdown = server.gui.add_dropdown(
        "Highlighted Pair",
        labels,
        initial_value="None",
    )

    pair_highlight: Any = None
    pair_markers: tuple[Any, Any] | None = None
    pair_labels: tuple[Any, Any] | None = None
    reason_label: Any = None
    highlighted_meshes: list[Any] = []

    def reset_mesh_highlights() -> None:
        nonlocal highlighted_meshes
        for mesh in highlighted_meshes:
            mesh.color = _COLLISION_GHOST_COLOR
            mesh.opacity = _COLLISION_GHOST_OPACITY
        highlighted_meshes = []

    def hide_overlays() -> None:
        for handle in (pair_highlight, reason_label):
            if handle is not None:
                handle.visible = False
        for group in (pair_markers, pair_labels):
            if group is not None:
                for handle in group:
                    handle.visible = False

    def update_pair_highlight() -> None:
        nonlocal pair_highlight, pair_markers, pair_labels, reason_label
        reset_mesh_highlights()

        if pair_dropdown.value == "None":
            hide_overlays()
            set_pair_focus(False)
            return

        pair = pair_by_label[pair_dropdown.value]
        link1 = pair.get("link1", "")
        link2 = pair.get("link2", "")
        reason = pair.get("reason", "unspecified")
        t1 = _link_transform(urdf, link1)
        t2 = _link_transform(urdf, link2)
        p1 = t1[:3, 3] if t1 is not None else None
        p2 = t2[:3, 3] if t2 is not None else None
        for link_name in (link1, link2):
            for mesh in _collision_mesh_handles(server, urdf, link_name):
                mesh.color = _PAIR_HIGHLIGHT_COLOR
                mesh.opacity = _PAIR_HIGHLIGHT_OPACITY
                highlighted_meshes.append(mesh)

        if p1 is None or p2 is None:
            hide_overlays()
            return

        points = np.array([[p1, p2]], dtype=np.float32)
        if pair_highlight is None:
            pair_highlight = server.scene.add_line_segments(
                "/robot/srdf_disabled_collision_pair",
                points=points,
                colors=_PAIR_HIGHLIGHT_COLOR,
                line_width=4.0,
            )
        else:
            pair_highlight.points = points
            pair_highlight.visible = True

        marker_positions = (p1, p2)
        label_offset = np.array([0.0, 0.0, 0.08])
        label_positions = (p1 + label_offset, p2 + label_offset)
        midpoint = 0.5 * (p1 + p2)

        if pair_markers is None:
            pair_markers = (
                server.scene.add_icosphere(
                    "/robot/srdf_disabled_collision_pair_link1",
                    radius=0.035,
                    color=_PAIR_HIGHLIGHT_COLOR,
                    position=marker_positions[0],
                ),
                server.scene.add_icosphere(
                    "/robot/srdf_disabled_collision_pair_link2",
                    radius=0.035,
                    color=_PAIR_HIGHLIGHT_COLOR,
                    position=marker_positions[1],
                ),
            )
        else:
            for marker, position in zip(pair_markers, marker_positions):
                marker.position = position
                marker.visible = True

        if pair_labels is None:
            pair_labels = (
                server.scene.add_label(
                    "/robot/srdf_disabled_collision_pair_label1",
                    text=link1,
                    position=label_positions[0],
                ),
                server.scene.add_label(
                    "/robot/srdf_disabled_collision_pair_label2",
                    text=link2,
                    position=label_positions[1],
                ),
            )
        else:
            for label, text, position in zip(
                pair_labels, (link1, link2), label_positions
            ):
                label.text = text
                label.position = position
                label.visible = True

        if reason_label is None:
            reason_label = server.scene.add_label(
                "/robot/srdf_disabled_collision_pair_reason",
                text=reason,
                position=midpoint,
                anchor="center-center",
            )
        else:
            reason_label.text = reason
            reason_label.position = midpoint
            reason_label.visible = True

        set_pair_focus(True)

    @pair_dropdown.on_update
    def _(_event) -> None:
        update_pair_highlight()

    update_callbacks.append(update_pair_highlight)
    update_pair_highlight()


def show_robot_description(
    description_name: str,
    commit: Optional[str] = None,
    port: int = 8080,
) -> None:
    """Show a robot description in viser, with its SRDF if it has one.

    This function starts a viser server and blocks until interrupted.

    Args:
        description_name: Name of the robot description.
        commit: If specified, check out that commit from the cloned robot
            description repository.
        port: Port used by the viser server.
    """
    module = _import_urdf_module(description_name, commit)

    server = viser.ViserServer(port=port)
    server.scene.set_up_direction("+z")
    server.scene.add_grid("/grid", width=2.0, height=2.0)
    server.scene.add_frame("/robot", show_axes=False)

    try:
        urdf, viser_urdf = _add_robot(
            server,
            description_name,
            commit,
            xacro_args=None,
            load_meshes=True,
            load_collision_meshes=True,
            root_node_name="/robot",
            collision_mesh_color_override=(0.1, 0.45, 1.0, 0.35),
        )
    except Exception:
        server.stop()
        raise
    viser_urdf.show_collision = False

    srdf_update_callbacks: list[Callable[[], None]] = []

    def apply_config(config: np.ndarray) -> None:
        viser_urdf.update_cfg(config)
        for callback in srdf_update_callbacks:
            callback()

    slider_handles = []
    initial_config = []
    with server.gui.add_folder("Joints"):
        for joint_name, (
            lower,
            upper,
        ) in viser_urdf.get_actuated_joint_limits().items():
            lower = lower if lower is not None else -np.pi
            upper = upper if upper is not None else np.pi
            initial_pos = (
                0.0 if lower < -0.1 and upper > 0.1 else (lower + upper) / 2.0
            )
            slider = server.gui.add_slider(
                joint_name,
                min=float(lower),
                max=float(upper),
                step=1e-3,
                initial_value=float(initial_pos),
            )
            slider_handles.append(slider)
            initial_config.append(float(initial_pos))

            @slider.on_update
            def _(_event) -> None:
                apply_config(
                    np.array([handle.value for handle in slider_handles])
                )

    apply_config(np.array(initial_config))

    with server.gui.add_folder("Visibility"):
        show_visual = server.gui.add_checkbox(
            "Show Visual",
            initial_value=viser_urdf.show_visual,
        )
        show_collision = server.gui.add_checkbox(
            "Show Collision",
            initial_value=viser_urdf.show_collision,
        )

        visibility_state = {
            "visual_requested": bool(show_visual.value),
            "collision_requested": bool(show_collision.value),
            "pair_focus": False,
            "syncing": False,
        }

        def sync_visibility() -> None:
            pair_focus = bool(visibility_state["pair_focus"])
            show_visual_actual = (
                bool(visibility_state["visual_requested"]) and not pair_focus
            )
            show_collision_actual = bool(
                visibility_state["collision_requested"] or pair_focus
            )
            visibility_state["syncing"] = True
            show_visual.value = show_visual_actual
            show_collision.value = show_collision_actual
            show_visual.disabled = pair_focus
            show_collision.disabled = pair_focus
            visibility_state["syncing"] = False
            viser_urdf.show_visual = show_visual_actual
            viser_urdf.show_collision = show_collision_actual

        def set_pair_focus(pair_focus: bool) -> None:
            visibility_state["pair_focus"] = pair_focus
            sync_visibility()

        @show_visual.on_update
        def _(_event) -> None:
            if visibility_state["syncing"]:
                return
            visibility_state["visual_requested"] = bool(show_visual.value)
            sync_visibility()

        @show_collision.on_update
        def _(_event) -> None:
            if visibility_state["syncing"]:
                return
            visibility_state["collision_requested"] = bool(
                show_collision.value
            )
            sync_visibility()

        sync_visibility()

    if has_description_path(module, "srdf"):
        srdf_path = get_srdf_path(module)
        srdf_root = ElementTree.parse(srdf_path).getroot()
        _add_srdf_gui(
            server,
            srdf_root,
            urdf,
            tuple(viser_urdf.get_actuated_joint_names()),
            slider_handles,
            apply_config,
            srdf_update_callbacks,
            set_pair_focus,
        )

    print(f"Viser server started at http://localhost:{server.get_port()}")
    threading.Event().wait()
