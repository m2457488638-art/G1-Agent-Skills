"""Scene edits in robot-relative millimetres. Motion requires separate IK checks."""

X_MM = (230, 460)
Y_MM = (-330, 330)


def valid_xy(x, y):
    return (
        type(x) is int
        and type(y) is int
        and X_MM[0] <= x <= X_MM[1]
        and Y_MM[0] <= y <= Y_MM[1]
    )
