"""rarm-relay: forward every input to the output with the same id.

dora can't rename outputs, so a module whose inner node names an output
differently from the module's interface (e.g. dora-openarm's ``state`` vs the
module's ``state_right``) wires it through this node, with the input id set
to the wanted name. Declare outputs that are never sent here too.
"""

import dora


def main() -> None:
    node = dora.Node()
    for event in node:
        if event["type"] == "INPUT":
            node.send_output(event["id"], event["value"], event["metadata"])


if __name__ == "__main__":
    main()
