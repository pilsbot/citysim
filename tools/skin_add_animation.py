#!/usr/bin/env python3
"""SPIKE (pilsbot_simulation#4): give a skin-only COLLADA file an animation.

Fortress (gz-sim 6 SceneManager::CreateActor) assumes the skin file brings
its own animation at index 0 and numbers the <animation> files from 1; a
skin without one makes LoadTrajectories dereference a null animation and
the server segfaults as soon as a sensor renders the actor. This copies the
<library_animations> of an animation file (same skeleton) into the skin.

Usage: skin_add_animation.py <skin.dae> <animation.dae>   (edits skin in place)
"""
import re
import sys

skin_path, anim_path = sys.argv[1:3]
skin = open(skin_path, encoding='utf-8').read()
anim = open(anim_path, encoding='utf-8').read()
if '<library_animations' in skin:
    sys.exit(f'{skin_path} already has animations')
lib = re.search(r'<library_animations>.*?</library_animations>', anim, re.S).group(0)
# COLLADA 1.4 order: library_animations goes before library_controllers etc.
m = re.search(r'\s*<library_(controllers|visual_scenes|geometries|effects|materials|images)', skin)
skin = skin[:m.start()] + '\n  ' + lib + skin[m.start():]
open(skin_path, 'w', encoding='utf-8').write(skin)
