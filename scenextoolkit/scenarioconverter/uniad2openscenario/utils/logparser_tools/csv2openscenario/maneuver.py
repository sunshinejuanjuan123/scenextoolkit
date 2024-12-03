from abc import abstractmethod
from scenariogeneration import xosc


class BaseManeuver:

    def __init__(self, scenario_name, maneuver_name, actor_name):
        self.scenario_name = scenario_name
        self.maneuver_name = maneuver_name
        self.actor_name = actor_name
        self.event = {}
        self._maneuver = None

    @property
    def maneuver(self):
        return self._maneuver

    @maneuver.setter
    def maneuver(self, maneuver_obj):
        self._maneuver = maneuver_obj

    def create_event(self, event_name, priority, start_triggers, actions, stop_triggers=None):
        event = xosc.Event(event_name, priority)
        event.add_trigger(start_triggers)
        for action_name, action in actions.items():
            event.add_action(action_name, action)
        if stop_triggers is not None:
            event.add_trigger(stop_triggers)
        self.event[event_name] = event

    @abstractmethod
    def create_maneuver(self):
        return NotImplemented


class TrajectoryManeuver(BaseManeuver):

    def __init__(self, scenario_name, maneuver_name, actor_name, traj, vertex, speed_x, speed_y):
        super().__init__(scenario_name, maneuver_name, actor_name)
        self.traj = traj
        self.vertex = vertex
        self.trigger_time = vertex[0]
        self.speed_x = speed_x
        self.speed_y = speed_y
        self.create_maneuver()

    def create_maneuver(self):
        maneuver = xosc.Maneuver(self.maneuver_name)
        traj = xosc.Trajectory(f'{self.actor_name}Traj', False)
        for i in range(len(self.speed_x)):
            str_speed_x = str(self.speed_x[i])
            str_speed_y = str(self.speed_y[i])
            speed_x_param = xosc.Parameter(f'speed_xy{i}', xosc.ParameterType.string, ','.join([str_speed_x, str_speed_y]))
            traj.add_parameter(speed_x_param)
        polyline = xosc.Polyline(self.vertex, self.traj)
        traj.add_shape(polyline)
        if hasattr(xosc,"FollowMode"):
            traj_action = xosc.FollowTrajectoryAction(traj, xosc.FollowMode.follow)
        else:
            traj_action = xosc.FollowTrajectoryAction(traj, xosc.FollowingMode.follow)
        actions = {f'{self.actor_name}Trajectory': traj_action}
        trig_cond = xosc.SimulationTimeCondition(self.trigger_time, rule=xosc.Rule.greaterOrEqual)
        trig = xosc.ValueTrigger('StartCondition', 0, xosc.ConditionEdge.rising,
                                 trig_cond)
        self.create_event('{}-Trajectory'.format(self.scenario_name), xosc.Priority.overwrite, trig, actions)
        maneuver.add_event(self.event['{}-Trajectory'.format(self.scenario_name)])
        self.maneuver = maneuver