from scenariogeneration import xosc, prettyprint
from abc import abstractmethod


class ScenarioBase:

    def __init__(self, name, config):
        self.entities = None
        self.user_defined_entities = {}
        self.event = {}
        self.maneuvers = {}
        self.maneuver_groups = {}
        self.acts = {}
        self.road = None
        self.running_stop_test_trigger = None
        self.param_declarations = None
        self.variable_declarations = None
        self.init = None
        self.story = None
        self.story_board = None
        self.catalog = None
        self.sce = None
        self.author = ''
        self.name = name
        self.config = config
        self.entity_config = config.get('entity', None)
        self.init_config = config.get('init', None)
        self.global_config = config.get('global', None)

    def create_vehicles(self, type_name, vehicle_name, property_file, vehicle_config):
        bounding_box = xosc.BoundingBox(**vehicle_config['bounding_box'])
        front_axle = xosc.Axle(**vehicle_config['front_axle'])
        rear_axle = xosc.Axle(**vehicle_config['rear_axle'])
        user_defined_veh = xosc.Vehicle('user_defined', xosc.VehicleCategory.car, bounding_box,
                                        front_axle, rear_axle, vehicle_config['max_speed'],
                                        vehicle_config['max_acceleration'], vehicle_config['max_deceleration'])
        user_defined_veh.add_property_file(property_file)
        user_defined_veh.add_property('type', type_name)
        self.user_defined_entities[vehicle_name] = user_defined_veh

    def create_vru(self, type_name, pedestrian_name, property_file, vru_config):
        bounding_box = xosc.BoundingBox(**vru_config['bounding_box'])
        front_axle = xosc.Axle(**vru_config['front_axle'])
        rear_axle = xosc.Axle(**vru_config['rear_axle'])
        user_defined_pedestrian = xosc.Vehicle('user_defined', xosc.VehicleCategory.bicycle, bounding_box,
                                               front_axle,
                                               rear_axle,
                                               vru_config['max_speed'],
                                               vru_config['max_acceleration'],
                                               vru_config['max_deceleration'])
        user_defined_pedestrian.add_property_file(property_file)
        user_defined_pedestrian.add_property('type', type_name)
        self.user_defined_entities[pedestrian_name] = user_defined_pedestrian

    def create_pedestrian(self, type_name, pedestrian_name, property_file,
                          pedestrian_config):
        bounding_box = xosc.BoundingBox(**pedestrian_config['bounding_box'])
        user_defined_pedestrian = xosc.Pedestrian(name='user_defined', mass=pedestrian_config['mass'],
                                                  category=xosc.PedestrianCategory.pedestrian,
                                                  boundingbox=bounding_box)
        user_defined_pedestrian.add_property_file(property_file)
        user_defined_pedestrian.add_property('type', type_name)
        self.user_defined_entities[pedestrian_name] = user_defined_pedestrian

    def create_obstacle(self, type_name, obstacle_name, property_file,
                        obstacle_config):
        bounding_box = xosc.BoundingBox(**obstacle_config['bounding_box'])
        user_defined_obstacle = xosc.MiscObject(name='user_defined', mass=obstacle_config['mass'],
                                                category=xosc.MiscObjectCategory.obstacle,
                                                boundingbox=bounding_box)
        user_defined_obstacle.add_property_file(property_file)
        user_defined_obstacle.add_property('type', type_name)
        self.user_defined_entities[obstacle_name] = user_defined_obstacle

    def create_road(self, road_file, scene_graph):
        self.road = xosc.RoadNetwork(
            roadfile=road_file, scenegraph=scene_graph
        )

    def create_params(self, *args, **kwargs):
        self.param_declarations = xosc.ParameterDeclarations()

    @abstractmethod
    def create_init(self, *args, **kwargs):
        return NotImplemented

    def create_maneuver(self, name, events):
        maneuver = xosc.Maneuver(name)
        for event in events:
            maneuver.add_event(event)
        self.maneuvers[name] = maneuver

    def create_maneuver_group(self, name, actor_name, maneuvers):
        maneuver_group = xosc.ManeuverGroup(name)
        maneuver_group.add_actor(actor_name)
        for maneuver in maneuvers:
            maneuver_group.add_maneuver(maneuver)
        self.maneuver_groups[actor_name] = maneuver_group

    @abstractmethod
    def create_story(self, *args, **kwargs):
        return NotImplemented

    def create_story_board(self, stop_trigger=None):  # Currently, one certain storyboard only contains single story
        if stop_trigger is not None:
            self.story_board = xosc.StoryBoard(self.init, stop_trigger)
        else:
            self.story_board = xosc.StoryBoard(self.init)
        self.story_board.add_story(self.story)

    def create_event(self, event_name, priority, triggers, actions):
        event = xosc.Event(event_name, priority)
        event.add_trigger(triggers)
        for action_name, action in actions.items():
            event.add_action(action_name, action)
        self.event[event_name] = event

    def create_act(self, act_name, maneuver_group,
                   start_trigger=None, stop_trigger=None):
        act = xosc.Act(act_name, start_trigger, stop_trigger)
        if type(maneuver_group) == dict:
            for item in maneuver_group.values():
                act.add_maneuver_group(item)
        else:
            act.add_maneuver_group(maneuver_group)
        self.acts[act_name] = act

    def create_catalog(self):
        self.catalog = xosc.Catalog()

    @staticmethod
    def create_default_start_triggers():
        start_trigger_cond = xosc.TraveledDistanceCondition(0.0)
        start_trigger_cond1 = xosc.SimulationTimeCondition(0, xosc.Rule.equalTo)
        start_trigger = xosc.EntityTrigger(
            'OverallStartCondition',
            0,
            xosc.ConditionEdge.rising,
            start_trigger_cond,
            'ego'
        )
        start_trigger1 = xosc.ValueTrigger(
            'StartTime',
            0,
            xosc.ConditionEdge.rising,
            start_trigger_cond1
        )
        start_triggers = xosc.ConditionGroup()
        start_triggers.add_condition(start_trigger)
        start_triggers.add_condition(start_trigger1)
        return start_triggers

    def create_scenario(self):
        self.sce = xosc.Scenario(
            self.name,
            self.author,
            parameters=self.param_declarations,
            entities=self.entities,
            storyboard=self.story_board,
            roadnetwork=self.road,
            catalog=self.catalog,
        )

    def generate(self):
        self.create_catalog()
        self.create_road(self.global_config['road_file'], self.global_config['scene_graph'])
        self.create_params()
        self.create_init()
        self.create_story()
        stop_trigger = None
        if self.running_stop_test_trigger:
            stop_trigger = self.create_stop_triggers()
        self.create_story_board(stop_trigger)
        self.create_scenario()

    def show(self):
        prettyprint(self.sce.get_element())

    def write(self, file_path):
        self.sce.write_xml(file_path)

    def create_stop_triggers(self):
        return None
