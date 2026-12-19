"""Measure both fixed joints from the same Gazebo server snapshot."""
import re
import subprocess
import time
from math import dist

def parse(text):
    links={}
    for section in re.split(r'(?m)^\s*-?\s*Link\s*:?\s*\[\d+\]',text)[1:]:
        name=re.search(r'Name:\s*(\S+)',section)
        pose=re.search(r'(?m)^\s*-?\s*Pose\s*\[ XYZ[^\n]*\n\s*\[([^\]]+)\]',section)
        if name and pose:
            links[name[1].split('::')[-1]]=tuple(map(float,pose[1].replace('|',' ').split()))
    return links

def main():
    for i in range(12):
        text=subprocess.check_output(['gz','model','-m','wildthumper'],text=True,timeout=10)
        links=parse(text)
        try:
            base,plate,arm=[links[k] for k in ('base_link','top_chassis_link','link1')]
        except KeyError:
            print(text[:900])
            raise SystemExit('Cannot read the three link poses. Check gz model output.')
        print(f'{i+1:2}  base-plate={dist(base,plate)*1000:.2f} mm  plate-link1={dist(plate,arm)*1000:.2f} mm  base-link1={dist(base,arm)*1000:.2f} mm',flush=True)
        time.sleep(.4)
if __name__=='__main__':main()
