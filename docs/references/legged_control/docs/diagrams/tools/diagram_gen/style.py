"""Shared formatting constants for every generated diagram (Formatting
Requirements, Sections 9-13). All geometry is expressed in CSS px on a common
routing grid G. The vector PDF export maps 1 px to 0.75 pt, so FS = 13 px gives
9.75 pt labels and FS_SUB = 12 px gives 9 pt subtitles at publication scale."""
import math

# ---------------- grid ----------------
G = 10                      # positioning / routing grid increment (px)


def up(v, m):
    return int(math.ceil(v / m)) * m


# ---------------- typography ----------------
FONT_FAMILY = 'Arial, Liberation Sans, Helvetica, sans-serif'
FONT_REG = '/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf'   # Arial metrics
FONT_BOLD = '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf'
FS = 13                     # primary label size (component names, data names)
FS_SUB = 12                 # subtitle size (data type, secondary component lines)
FS_GROUP = 13               # subsystem title size (bold)
FS_TITLE = 18               # diagram title size (bold)
FS_MATH = 15                # typeset equation size (Computer Modern / MathJax read smaller than Arial)
ASPECT = 4 / 3              # preferred width : height of component (non-data) boxes
ASPECT_GAP = 80             # min vertical gap kept to neighbouring boxes when growing toward ASPECT (>= TERM + BOX_CLR + PAR_SEP + G)
LH = 16                     # line height for FS lines
LH_SUB = 15                 # line height for FS_SUB lines

# ---------------- boxes ----------------
PAD_X = 12                  # horizontal internal padding
PAD_Y = 7                   # vertical internal padding
PAD_Y_DATA = 5              # vertical padding of (compact) data boxes
MIN_W = 80                  # minimum box width
MIN_H = 40                  # minimum box height (data and components)
W_STEP = 20                 # box widths snap to this
H_STEP = 10                 # box heights snap to this
GROUP_PAD = 30              # subsystem boundary padding around members
GROUP_TOP = 40              # subsystem boundary top band (title + clearance)
GROUP_TITLE_H = 24          # reserved title band height
OUTER_MARGIN = 60           # canvas margin

# ---------------- strokes ----------------
EDGE_COLOR = '#262626'
EDGE_W = 1.5
DATA_W = 2.5
PROC_W = 1.5
GROUP_W = 1.5
GROUP_DASH = '8 4'
EXT_DASH = '8 4'

# ---------------- connectors ----------------
ARROW_L = 9                 # arrowhead length
ARROW_HW = 4                # arrowhead half width
R_JUMP = 5                  # semicircular line-jump radius
DOT_R = 3.5                 # junction dot radius
# minimum terminal straight segment: max(two grid increments, three arrowhead lengths), on grid
TERM = up(max(2 * G, 3 * ARROW_L), G)          # = 30 px
PAR_SEP = 2 * G             # min separation between independent parallel connectors
BOX_CLR = 2 * G             # min clearance between a connector and an unrelated box
BEND_CLR = 2 * G            # min straight length between consecutive bends
JUNC_CLR = 2 * G            # min distance between jumps / junctions / bends / arrowheads
PORT_SEP = 2 * G            # min separation between adjacent ports on a side
COL_GAP = 100               # default horizontal gap between box columns (>= 2*TERM + PAR_SEP*2)

# ---------------- colours (implementation ownership, legged_control copy) ----------------
# Same palette as EECE555x_Project_Diagrams; the meanings are re-assigned for this reference
# repository (qiayuanl/legged_control), whose code is all third-party from our point of view.
KIND = {  # fill, stroke, strokeWidth, bold
    'data': ('#ffffff', '#000000', DATA_W, True),
    'lc': ('#ffe4cc', '#a35420', PROC_W, False),       # legged_control's own code
    'adapt': ('#fff3bf', '#b08900', PROC_W, False),    # copied / adapted from ocs2_legged_robot
    'lib': ('#ffe0df', '#a23c3c', PROC_W, False),      # OCS2, pinocchio, qpOASES, HPIPM (used as-is)
    'ros': ('#ddecff', '#365d9b', PROC_W, False),      # ROS 1 / ros_control / Gazebo / Unitree SDK
    'unused': ('#eeeeee', '#6b6b6b', PROC_W, False),   # present but not used by the default controller
}
GSTROKE = {'lc': '#a35420', 'adapt': '#b08900', 'lib': '#a23c3c', 'ros': '#365d9b', 'unused': '#6b6b6b'}
LEGEND = [
    ('lc', 'legged_control implementation'),
    ('adapt', 'Adapted from ocs2_legged_robot'),
    ('lib', 'Third-party library (OCS2, pinocchio, qpOASES)'),
    ('ros', 'ROS 1 / ros_control / Gazebo / Unitree SDK'),
    ('unused', 'Present, not used by the default controller'),
    ('data', 'Data object'),
]
