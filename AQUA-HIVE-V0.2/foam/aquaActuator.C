// SPDX-License-Identifier: GPL-3.0-or-later
#include "sixDoFRigidBodyMotionRestraint.H"
#include "sixDoFRigidBodyMotion.H"
#include "addToRunTimeSelectionTable.H"
#include "fvCFD.H"
#include "Pstream.H"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <thread>

namespace Foam
{
namespace sixDoFRigidBodyMotionRestraints
{
class aquaActuator : public sixDoFRigidBodyMotionRestraint
{
    label id_;
    point reference_;
    mutable long lastEpoch_ = -1;

    static void publish(const fileName& name, const std::ostringstream& data)
    {
        const fileName staging(name + ".tmp");
        {
            std::ofstream stream(staging.c_str());
            stream << data.str();
            if (!stream)
            {
                FatalErrorInFunction << "Unable to publish " << name << exit(FatalError);
            }
        }
        if (std::rename(staging.c_str(), name.c_str()))
        {
            FatalErrorInFunction << "Unable to move " << staging << exit(FatalError);
        }
    }

    void request
    (
        const sixDoFRigidBodyMotion& motion,
        const fileName& folder,
        const long epoch
    ) const
    {
        const fvMesh& mesh = motion.time().lookupObject<fvMesh>(polyMesh::defaultRegion);
        const auto& velocity = mesh.lookupObject<volVectorField>("U");
        const auto& phase = mesh.lookupObject<volScalarField>("alpha.water");
        std::ifstream points((folder/"points").c_str());
        std::ostringstream response;
        response << std::setprecision(13) << epoch << ' ' << motion.time().value() << '\n';
        long index;
        double x, y, z;
        while (points >> index >> x >> y >> z)
        {
            label cell = mesh.findCell(point(x,y,z));
            if (cell >= 0 && phase[cell] < 0.5)
            {
                cell = mesh.findCell(point(x,y,z-0.12));
            }
            const vector value(cell >= 0 ? velocity[cell] : vector::zero);
            response << index << ' ' << (cell >= 0)
                     << ' ' << value.x() << ' ' << value.y() << ' ' << value.z() << '\n';
        }
        publish(folder/"request", response);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (std::chrono::steady_clock::now() < deadline)
        {
            std::ifstream ready((folder/"ready").c_str());
            long current = -1;
            if (ready >> current && current == epoch)
            {
                lastEpoch_ = epoch;
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
        FatalErrorInFunction << "Controller did not acknowledge epoch " << epoch << exit(FatalError);
    }

public:
    TypeName("aquaActuator");

    aquaActuator(const word& name, const dictionary& input) :
        sixDoFRigidBodyMotionRestraint(name, input),
        id_(input.get<label>("id")),
        reference_(input.get<point>("reference"))
    {}

    autoPtr<sixDoFRigidBodyMotionRestraint> clone() const override
    {
        return autoPtr<sixDoFRigidBodyMotionRestraint>(new aquaActuator(*this));
    }

    void restrain
    (
        const sixDoFRigidBodyMotion& motion,
        vector& at,
        vector& force,
        vector& torque
    ) const override
    {
        if (Pstream::parRun())
        {
            FatalErrorInFunction << "AQUA lockstep coupling currently requires a serial solver." << exit(FatalError);
        }
        const fileName folder(motion.time().path()/"bridge");
        const word tag(Foam::name(id_));
        const point origin = motion.transform(reference_);
        const auto& rotation = motion.orientation();
        const vector axis = rotation & vector(1,0,0);
        const vector velocity = motion.v();
        if (mag(velocity) > 6 || mag(motion.omega()) > 8)
        {
            FatalErrorInFunction << "Vessel " << id_
                << " exceeded the diagnostic motion envelope: velocity " << velocity
                << ", angular velocity " << motion.omega() << exit(FatalError);
        }
        std::ostringstream state;
        state << std::setprecision(13)
              << motion.time().value() << ' ' << origin.x() << ' ' << origin.y() << ' ' << origin.z()
              << ' ' << velocity.x() << ' ' << velocity.y() << ' ' << velocity.z()
              << ' ' << std::atan2(axis.y(),axis.x()) << ' ' << motion.omega().z() << '\n';
        publish(folder/("state"+tag), state);

        const long epoch = std::floor((motion.time().value() + 1e-7) * 10.);
        if (id_ == 0 && epoch > lastEpoch_)
        {
            request(motion, folder, epoch);
        }
        std::ifstream command((folder/("command"+tag)).c_str());
        scalar port = 0, starboard = 0, flow = 0, yaw = 0;
        if (!(command >> port >> starboard >> flow >> yaw))
        {
            FatalErrorInFunction << "Missing actuator command for vessel " << id_ << exit(FatalError);
        }
        const scalar area = 0.00196349540849;
        const scalar jet = 998.2*flow*flow/area;
        const vector portForce = rotation & vector(port,0,0);
        const vector starboardForce = rotation & vector(starboard,0,0);
        const vector jetForce = rotation & vector(-jet*std::cos(yaw),-jet*std::sin(yaw),0);
        const point portLocation = origin+(rotation & vector(-1.57,1.007,-.23));
        const point starboardLocation = origin+(rotation & vector(-1.57,-1.007,-.23));
        const point jetLocation = origin+(rotation & vector(1.34,0,-.12));
        at = motion.centreOfRotation();
        force = portForce+starboardForce+jetForce;
        torque = ((portLocation-at)^portForce)
                +((starboardLocation-at)^starboardForce)
                +((jetLocation-at)^jetForce);

        std::ostringstream water;
        water << std::setprecision(13);
        auto streamForce = [&](const point& location, const vector& hullForce)
        {
            const point sample = location - 0.26*axis;
            water << sample.x() << ' ' << sample.y() << ' ' << sample.z()
                  << ' ' << -hullForce.x() << ' ' << -hullForce.y() << ' ' << -hullForce.z() << '\n';
        };
        streamForce(portLocation,portForce);
        streamForce(starboardLocation,starboardForce);
        streamForce(jetLocation + .56*axis,jetForce);
        publish(folder/("water"+tag), water);
    }

    void write(Ostream& out) const override
    {
        out.writeEntry("id", id_);
        out.writeEntry("reference", reference_);
    }
};

defineTypeNameAndDebug(aquaActuator, 0);
addToRunTimeSelectionTable(sixDoFRigidBodyMotionRestraint, aquaActuator, dictionary);
}
}
