2026-12-29: every path file that was in task/csv when map.yaml was switched to the NEW tag layout.
Their group_id values are tag numbers of the OLD layout (config/map_layout_before_20261229.yaml).
The same numbers now name DIFFERENT places, and a joint replay checks nothing: do NOT copy these
back into task/csv. New paths come from the planner for the new stop poses.
