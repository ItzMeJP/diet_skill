import rclpy

from task_manager_server.skill_class import SkillSetup, \
                                            SkillExecution, \
                                            SkillAnalysis

LOGGER = rclpy.logging.get_logger('DietEstimation_Skill_Client')


class DietEstimationSkillSetup(SkillSetup):
    pass


class DietEstimationSkillExecution(SkillExecution):
    pass


class DietEstimationSkillAnalysis(SkillAnalysis):
    def set_outcomes(self, outcomes=None):
        return ['preempted', 'aborted', 'succeeded', "outcome"]
