import json
import os
from pathlib import Path

class Paths:
    GEN_PATH = os.path.dirname(__file__)

    def gen_path(filename):
        return os.path.join(Paths.GEN_PATH, filename)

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

def planner_test_cases(planner, content):
    for (scenario, startegy) in dot_product(content["scenarios"], content["strategies"]):
        yield Content("TestSection.ipp") \
        .replace("THE_PLANNER", planner) \
        .replace("THE_TYPE_PLANNER", f"{planner}::Planner") \
        .replace("THE_SCENARIO", scenario) \
        .replace("THE_STRATEGY", startegy).content

def gen_planner_test(planner, content):
    sections = '\n'.join(planner_test_cases(planner, content))

    Content("MultiThreadedPlannersTest.ipp") \
    .replace("THE_TESTS", sections) \
    .print(Paths.gen_path(f"{planner}Test.cpp"))

def main():
    dest_path = Path(Paths.GEN_PATH)
    for p in dest_path.glob("*.cpp"):
        os.remove(p)

    with open(Paths.gen_path("recipe.json"), "r", encoding="utf-8") as file:
        data = json.load(file)

    for planner, cases in data.items():
        gen_planner_test(planner, cases)

if __name__ == '__main__':
    main()
