
import os
import json
import logging
from typing import List


from mapxtoolkit.config.converter import config, update_config
from mapxtoolkit.utils.timer import Timer
from mapxtoolkit.utils.file import check_input_dict, check_output_file_path
from mapxtoolkit.utils.printer import gprint, rprint
from mapxtoolkit.mapparser.gacegomap import GACEgoHDMap
from mapxtoolkit.mapconverter.utils.base import BaseConverter


class GACEgoHDMapAdapator(BaseConverter):

    def __init__(self, input_path: str, config_yaml_path: str = None, print_basic_info: bool = True,) -> None:
        self._timer = Timer()
        self._hdmap = None
        self._hdmap_dict = None
        self._print_basic_info = print_basic_info

        if config_yaml_path is not None:
            update_config(config, config_yaml_path)

        self.reload(input_path)

    def reload(self, input_path: str):
        self._input_path = input_path
        self._timer.start('load')

        try:
            self._hdmap = check_input_dict(input_path)

        except Exception as e:
            logging.error("[ MapXToolkit ] Loading [%s] error due to: %s. " % (input_path, repr(e)))
            return self

        self._hdmap_dict = None
        self._export_file_name = None
        self._timer.finish('load')
        return self

    def convert(self,
                frame: str,
                origin=(120, 30, 0),
                selected_boundary: List[list] = None,
                include_ids: List[str] = None,
                exclude_ids: List[str] = None,
                ):
        """ 转换
        * `frame`: 地图帧.
        * `origin`: ENU 原点经纬高.
        * `selected_boundary`: 维持接口完整性, 暂不使用.
        * `include_ids`: 维持接口完整性, 暂不使用.
        * `exclude_ids`: 维持接口完整性, 暂不使用.
        """
        if self._hdmap is None:
            logging.error("[ MapXToolkit ] HDMap is not loaded!")
            return self

        self._timer.start('convert')
        try:
            self._hdmap_dict = GACEgoHDMap(self._hdmap, frame, origin=origin).to_dict(revise_data=True, hierarchically_output=False, json_indent=2)

        except (AttributeError, KeyError):
            logging.error("[ MapXToolkit ] Converting error due to incomplete map structure: %s" % self._input_path)
            self._hdmap_dict = None
            return self

        self._timer.finish('convert')

        if self._print_basic_info:
            gprint("[ MapXToolkit ] Successfully Converted!")

        return self

    def get(self) -> dict:
        return self._hdmap_dict

    def write(self, output_path: str):
        self._timer.start('write')

        self._export_file_name = output_path
        check_output_file_path(output_path)

        with open(output_path, 'w') as fp:
            json.dump(self.get(), fp)

        logging.info('[ MapXToolkit ] {} is writed!'.format(output_path))
        self._timer.finish('write')
        return self

    def statisticize(self):
        print('[ MapXToolkit ] Load:     {:8.3f} s'.format(self._timer.duration("load")))
        print('[ MapXToolkit ] Convert:  {:8.3f} s'.format(self._timer.duration("convert")))
        print('[ MapXToolkit ] Write:    {:8.3f} s'.format(self._timer.duration("write")))

        if self._export_file_name is not None:
            print('[ MapXToolkit ] Size:     {:7.2f} MB'.format(os.path.getsize(self._export_file_name)/1024/1024))

        return self

    def plot(self,  plot_input: bool = False, figsize=(8, 6), title: str = None, show_fig: bool = True, save_fig_path: str = None):
        """ 绘图. """
        plot_kargs = {'figsize': figsize, 'title': title, 'show_fig': show_fig, 'save_fig_path': save_fig_path}

        if plot_input:
            from mapxtoolkit.mapviewer.gacegomap import plot_gacegomap
            plot_gacegomap(self._input_path, **plot_kargs)

        elif self._hdmap_dict is not None:
            from mapxtoolkit.mapviewer.senseauto import plot_senseauto
            plot_senseauto(self._hdmap_dict, **plot_kargs)


if __name__ == '__main__':
    import matplotlib
    matplotlib.use('TkAgg')

    logging.getLogger().setLevel(logging.WARN)

    input_map_path = '/home/SENSETIME/zhangwenbo2/Downloads/tx_hdmap_0704_shqy.json'

    output_hdmap_json = 'GACEgoMap_to_HDMap.tmp.json'

    converter = GACEgoHDMapAdapator(input_map_path)
    converter.convert("1708933786834512653").write(output_hdmap_json).statisticize()
    converter.plot(plot_input=True)

