import os
import scenextoolkit


class CommonSettings:
    aoss_conf = os.path.join(os.path.dirname(os.path.dirname(scenextoolkit.__file__)),
                             'test/data/aoss.conf')
    scenextoolkit_root = os.path.dirname(os.path.dirname(scenextoolkit.__file__))
