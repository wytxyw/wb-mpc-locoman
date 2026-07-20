from .ocp_centroidal_vel import OCPCentroidalVel
from .ocp_centroidal_acc import OCPCentroidalAcc
from .ocp_whole_body_acc import OCPWholeBodyAcc
from .ocp_whole_body_aba import OCPWholeBodyABA
from .ocp_whole_body_rnea import OCPWholeBodyRNEA
from .ocp_whole_body_rnea_suf import OCPWholeBodyRNEASUF


def make_ocp(
    dynamics,
    dyn_args,
    friction_model="coulomb",
    friction_mu=0.9,
    friction_sides=4,
    **kwargs,
):
    ocp_classes = {
        "centroidal_vel": OCPCentroidalVel,
        "centroidal_acc": OCPCentroidalAcc,
        "whole_body_acc": OCPWholeBodyAcc,
        "whole_body_aba": OCPWholeBodyABA,
        "whole_body_rnea": OCPWholeBodyRNEA,
        "whole_body_rnea_suf": OCPWholeBodyRNEASUF,
    }

    if dynamics not in ocp_classes:
        raise ValueError(f"Unknown dynamics type: {dynamics}")

    args = dyn_args.copy()
    args.update(kwargs)

    ocp = ocp_classes[dynamics](**args)
    ocp.set_friction_model(friction_model, friction_mu, friction_sides)
    if dynamics == "whole_body_rnea_suf" and friction_model != "pyramid":
        raise ValueError(
            "whole_body_rnea_suf requires friction_model='pyramid' so the "
            "nominal OCP and SUF use the same friction constraints"
        )
    ocp.setup_problem()
    ocp.set_weights()

    return ocp
