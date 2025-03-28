import os
import json

pvb_path = "/Users/lihan1/Desktop/pvb0317/pvb_1221_500_dazhuo.json"
cmd_path = os.path.join(os.path.dirname(__file__), "cmd.tmp.txt")
pvbs = json.load(open(pvb_path))
cmds = open(cmd_path, "w")
for pvb in pvbs:
    input_ = json.dumps(pvb,separators=(',', ':'))
    
    cmd_template = f"""sceneconverter -i '{input_}' -o /pvb -d -c -u -s private_cloud:s3://scenex-data-3dgs/GT/PVB_1221_500_dazhuo_PRE --productline papgt_prelabel; rm -rf /pvb"""
    cmds.write(cmd_template)
    cmds.write("\n")
cmds.close()