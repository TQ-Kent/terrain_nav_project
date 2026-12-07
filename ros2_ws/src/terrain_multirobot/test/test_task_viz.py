from terrain_multirobot.task_publisher_node import task_viz


def test_disc_and_label_per_task():
    m = task_viz([{'id': 0, 'x': 1.0, 'y': 2.0, 'done': True, 'robot': 2}]).markers
    assert [x.ns for x in m] == ['disc', 'label']
    assert m[0].color.g > m[0].color.r and m[1].text == 'T0 R2'
