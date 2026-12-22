"""Read-only counts for the design study. No game files are needed by Perihelion."""

import argparse
from collections import Counter
from pathlib import Path
import re


def fields(path):
    """Yield (block path, key, value) for the subset of stock text used here."""
    stack = []
    pending = ""
    # Some example descriptions have legacy bytes. Preserve them without
    # guessing an encoding. All structural tokens used here are ASCII.
    for line in path.read_text(encoding="utf-8-sig", errors="surrogateescape").splitlines():
        for token in re.findall(r"[{}]|[^{}]+", line.partition("//")[0]):
            token = token.strip()
            if not token:
                continue
            if token == "{":
                if not pending:
                    raise ValueError(f"Unnamed block in {path}")
                stack.append(pending)
                pending = ""
            elif token == "}":
                stack.pop()
            elif "=" in token:
                key, value = token.split("=", 1)
                yield tuple(stack), key.strip(), value.strip()
            else:
                pending = token
    if stack:
        raise ValueError(f"Unclosed block in {path}")


def is_tree(nodes, edges):
    """Require one root, exactly one parent per other node and full reachability."""
    children = {node: [] for node in nodes}
    if len(children) != len(nodes) or len(edges) != len(nodes) - 1:
        return False
    roots = set(nodes)
    for parent, child in edges:
        if parent not in children or child not in roots:
            return False
        roots.remove(child)
        children[parent].append(child)
    visited = set()
    todo = list(roots)
    while todo:
        node = todo.pop()
        if node in visited:
            return False
        visited.add(node)
        todo.extend(children[node])
    return len(visited) == len(nodes)


def check_cuts(nodes, edges, references):
    """Count fuel references crossing each hypothetical cut, one cut at a time."""
    children = {node: [] for node in nodes}
    for parent, child in edges:
        children[parent].append(child)
    ids = {n.rsplit("_", 1)[-1]: n for n in nodes}
    if len(ids) != len(nodes):
        raise ValueError("Ambiguous part suffixes")
    feeds = [(n, ids[t]) for n, t in references if n.startswith("fuelLine_")]
    cuts = Counter()
    for node in nodes:
        if not node.startswith("radialDecoupler"):
            continue
        branch = set()
        todo = [node]
        while todo:
            part = todo.pop()
            branch.add(part)
            todo.extend(children[part])
        crossings = sum((a in branch) != (b in branch) for a, b in feeds)
        cuts[len(branch), crossings] += 1
    print("  (branch size, crossing feeds) counts", dict(sorted(cuts.items())))


def audit(root):
    squad = root / "GameData" / "Squad"
    configs = sorted((squad / "Parts").rglob("*.cfg"))
    modules = Counter()
    parts = multiple = engines = stores = 0
    for path in configs:
        rows = list(fields(path))
        names = [v for block, k, v in rows if block == ("PART",) and k == "name"]
        if not names and path.name == "VariantThemes.cfg":
            continue
        if len(names) != 1:
            raise ValueError(f"Expected one named part in {path}")
        roles = [v for b, k, v in rows if b == ("PART", "MODULE") and k == "name"]
        modules.update(roles)
        parts += 1
        multiple += len(roles) >= 2
        engines += bool({"ModuleEngines", "ModuleEnginesFX"}.intersection(roles))
        stores += any(b == ("PART", "RESOURCE") and k == "name" for b, k, v in rows)
    if not parts:
        raise ValueError("No stock part definitions found")
    resources = squad / "Resources" / "ResourcesGeneric.cfg"
    modes = Counter(v for b, k, v in fields(resources)
                    if b == ("RESOURCE_DEFINITION",) and k == "flowMode")
    print(f"{len(configs)} configs, {parts} named parts, {modules.total()} module entries, "
          f"{len(modules)} distinct module names")
    print(f"{multiple} with multiple modules, {engines} with engine modules, "
          f"{stores} with direct resource storage")
    print("Resource flow declarations", dict(sorted(modes.items())))

    for folder in ("VAB", "SPH"):
        files = sorted((root / "Ships" / folder).glob("*.craft"))
        if not files:
            raise ValueError(f"No stock examples in Ships/{folder}")
        sizes, targets = [], Counter()
        links = trees = extra = resolved = 0
        for path in files:
            nodes, edges, references = [], [], []
            for block, key, value in fields(path):
                if block == ("PART",) and key == "part":
                    nodes.append(value)
                elif block == ("PART",) and key == "link":
                    edges.append((nodes[-1], value))
                elif block == ("PART", "PARTDATA") and key == "tgt":
                    references.append((nodes[-1], value))
            tree = is_tree(nodes, edges)
            if not tree:
                print("Check attachment graph", path.name)
            trees += tree
            sizes.append(len(nodes))
            links += len(edges)
            extra += bool(references)
            ids = Counter(n.rsplit("_", 1)[-1] for n in nodes)
            for node, target in references:
                kind = node.rsplit("_", 1)[0]
                targets[kind] += 1
                if ids[target] == 1:
                    resolved += 1
                else:
                    print(path.name, kind, "target", target, "matches", ids[target])
            if path.stem in ("Ion-Powered Space Probe", "Kerbal X"):
                print(path.stem, len(nodes), "instances,", len(edges), "links,",
                      len(references), "other targets")
                if tree and path.stem == "Kerbal X":
                    check_cuts(nodes, edges, references)
        print(f"{folder} has {trees}/{len(files)} trees, {sum(sizes)} instances "
              f"({min(sizes)} to {max(sizes)}), {links} links")
        print(f"  {extra} craft have additional targets, {resolved}/{targets.total()} "
              f"uniquely matched by ID suffix", dict(sorted(targets.items())))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("installation", type=Path, help="Local KSP 1.12.5 folder")
    audit(parser.parse_args().installation)
