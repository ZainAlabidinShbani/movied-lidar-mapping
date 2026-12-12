from raphael_realtime_ui.telemetry import project, subscription_requests


def test_audit_map_and_findings_are_allowed_by_the_dashboard_bridge():
    request = next(row for row in subscription_requests() if row['topic'] == '/raphael/ui/map')
    assert request['type'] == 'nav_msgs/msg/OccupancyGrid'
    grid = {'info': {'width': 2, 'height': 1}, 'data': [0, -1]}
    assert project({'op': 'publish', 'topic': '/raphael/ui/map', 'msg': grid}) == ('audit_map', grid)
    sample = '{"finding_id":"door-width","status":"review","details":{"door_state":"ajar"}}'
    kind, finding = project({'op': 'publish', 'topic': '/raphael/ui/findings', 'msg': {'data': sample}})
    assert kind == 'finding'
    assert finding['details']['door_state'] == 'ajar'


def test_bridge_is_subscribe_only_and_control_is_unmapped():
    assert all(request['op'] == 'subscribe' for request in subscription_requests())
    assert project({'op': 'publish', 'topic': '/raphael/cmd_vel', 'msg': {}}) is None


def test_reject_bad_grids_and_accept_good_grid():
    packet = {'op': 'publish', 'topic': '/map',
              'msg': {'info': {'width': 2, 'height': 1}, 'data': [-1, 0]}}
    assert project(packet) == ('map', packet['msg'])
    packet['msg']['info']['height'] = 2
    assert project(packet) is None


def test_findings_require_known_status_and_id():
    packet = {'op': 'publish', 'topic': '/raphael/ui/findings',
              'msg': {'data': '{"finding_id":"a","status":"fail"}'}}
    assert project(packet) == ('finding', {'finding_id': 'a', 'status': 'fail'})
    packet['msg']['data'] = '{"finding_id":"a","status":"invalid"}'
    assert project(packet) is None
