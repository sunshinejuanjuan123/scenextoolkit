#!/usr/bin/python2.7
# run in qgis

import json
from qgis.PyQt.QtWidgets import QFileDialog

fileName = QFileDialog.getSaveFileName(None,
                                       "Save delivery json file", "~/test.json", "json (*.json)")

layer = iface.activeLayer()
selection = layer.selectedFeatures()

data_tags = []

for feature in selection:
    data_tags.append(json.loads(feature["data-tag"]))

with open(fileName, 'w') as outfile:
    json.dump(data_tags, outfile)
