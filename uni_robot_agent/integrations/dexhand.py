"""Compose shared coordinated dexterous-hand and arm control for prepared episodes."""
from uni_robot_agent.integrations.composition import ToolModule
from uni_robot_agent.integrations.episode_tools import EPISODE_MODULE, SCENE_MODULE, SKILLS_MODULE
from uni_robot_agent.tools.dexhand.provider import DexHandTools, tool_policies

DEXHAND_MODULE = ToolModule("dexhand", lambda session: DexHandTools(session.episode), tool_policies())
DIRECT_TOOLS = (SKILLS_MODULE, SCENE_MODULE, DEXHAND_MODULE, EPISODE_MODULE)
