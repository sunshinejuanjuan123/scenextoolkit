import time
import threading

# 处理进度线程
class ProgressThread(threading.Thread):
    def __init__(self, queue, total_tasks):
        super(ProgressThread, self).__init__()
        self.queue = queue
        self.total_tasks = total_tasks
        self.start_time = time.time()
        self.completed_tasks = 0  # 记录已完成的任务数

    def run(self):
        print(f'\rProcessing... {0:.2f}% completed. Elapsed time: {0:.2f}s', end='')
        while True:
            self.completed_tasks += self.queue.get()
            percent = (self.completed_tasks / self.total_tasks) * 100
            elapsed_time = time.time() - self.start_time
            print(f'\rProcessing... {percent:.2f}% completed. Elapsed time: {elapsed_time:.2f}s', end='')
            
            if self.completed_tasks == self.total_tasks:
                print('\nAll tasks have been completed!')
                break
            else:
                time.sleep(0.1)