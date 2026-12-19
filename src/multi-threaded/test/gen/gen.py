import json
import os

class Paths:
    GEN_PATH = os.path.dirname(__file__)
    SRC_PATH = os.path.abspath(os.path.join(GEN_PATH, ".."))

    def gen_path(filename):
        return os.path.join(Paths.GEN_PATH, filename)
    
    def src_path(filename):
        return os.path.join(Paths.SRC_PATH, filename)

class Content:
    def __init__(self, filename):
        path = Paths.gen_path(filename)
        with open(path, 'r') as fd:
            self.content = fd.read()

    def replace(self, name, value):
        self.content = self.content.replace("${}".format(name), value)
        return self

    def print(self, path):
        with open(path, 'w') as fd:
            fd.write(self.content)

def dot_product(it_a, it_b):
    for a in it_a:
        for b in it_b:
            yield (a, b)

def test_cases():
    with open(Paths.gen_path("recipe.json"), "r", encoding="utf-8") as file:
        data = json.load(file)

    for planner, cases in data.items():
        for (scenario, startegy) in dot_product(cases["scenarios"], cases["strategies"]):
            yield Content("TestSection.ipp") \
            .replace("THE_PLANNER", planner) \
            .replace("THE_SCENARIO", scenario) \
            .replace("THE_STRATEGY", startegy).content

def main():
    sections = '\n'.join(test_cases())

    Content("MultiThreadedPlannersTest.ipp") \
    .replace("THE_TESTS", sections) \
    .print(Paths.src_path("MultiThreadedPlannersTest.cpp"))

if __name__ == '__main__':
    main()
