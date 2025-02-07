import os
import scenextoolkit


class CommonSettings:
    aoss_conf = os.path.join(os.path.dirname(scenextoolkit.__file__),
                             'config/aoss.conf')
    scenextoolkit_root = os.path.dirname(os.path.dirname(scenextoolkit.__file__))
