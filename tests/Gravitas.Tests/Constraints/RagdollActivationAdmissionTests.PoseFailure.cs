namespace Gravitas.Tests.Constraints;

/// <content>Identifies the host conversion failure exercised by each admission case.</content>
public sealed partial class RagdollActivationAdmissionTests
{
    /// <summary>Distinguishes an invalid host basis from a failed conversion or projected shear.</summary>
    public enum PoseFailure
    {
        UnrepresentablePosition,
        SingularScale,
        ProjectedShear
    }
}
