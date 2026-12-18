# SPDX-License-Identifier: GPL-3.0-only
"""LIBERO Goal scene names and their browser instructions."""
TASKS = {
    "cheese": ("put_the_cream_cheese_in_the_bowl", "把奶油奶酪放进碗里"),
    "stove": ("put_the_bowl_on_the_stove", "把碗放到炉灶上"),
    "drawer": ("open_the_middle_drawer_of_the_cabinet", "拉开柜子的中层抽屉"),
    "drawer_cheese": (
        "open_the_middle_drawer_of_the_cabinet",
        "拉开中层抽屉，把奶油奶酪放进去",
    ),
    "plate": ("push_the_plate_to_the_front_of_the_stove", "把盘子推到炉灶前方"),
}

DEFAULT_TASK = "drawer_cheese"
TASK_NAMES = (*TASKS, "bowl")
