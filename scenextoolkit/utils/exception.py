import inspect
import traceback

from scenextoolkit.utils.log import logger


def is_class_method(func):
    """
    Checks if a given function is a class method.
    """
    signature = inspect.signature(func)
    return 'self' in signature.parameters


def exception_handler(func):
    def exception_logging(e):
        tb_string = ""
        for frame in traceback.extract_tb(e.__traceback__):
            tb_string += '  File: {}, Line: {}, in: {}\n    {}\n'.format(frame[0], frame[1], frame[2], frame[3])
        logger.error('Exception {} occurred in {}\n{}'.format(str(e), func.__name__, tb_string))

    def wrapped_func(*args, **kwargs):
        try:
            return func(*args, **kwargs)
        except KeyboardInterrupt as e:
            exception_logging(e)
            raise e
        except BaseException as e:
            exception_logging(e)

    def wrapped_class_method(self, *args, **kwargs):
        try:
            return func(self, *args, **kwargs)
        except KeyboardInterrupt as e:
            exception_logging(e)
            raise e
        except BaseException as e:
            exception_logging(e)

    if is_class_method(func):
        return wrapped_class_method
    else:
        return wrapped_func
