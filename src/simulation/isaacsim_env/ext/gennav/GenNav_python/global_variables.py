# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

EXTENSION_TITLE = "GenNav"

EXTENSION_DESCRIPTION = ""

AVAILABLE_SCENE = ['hospital', 'debug_scene',  'shoppingMall'] # first one is the default scene

PHYSICS_DT = 1/360.0
RENDERING_DT = 1/10.0
RECORDING_DT = 1/360.0

DONE_THRESH = 0.5

NUM_OF_ROBOTS = 0