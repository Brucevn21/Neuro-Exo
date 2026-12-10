// Located in Testing_SVM module

// INPUTS:
// Resulting Folder Path (open save folder)
// errorin
// EEG in
// Max_limit (MAX POSITION FROM ARM SET UP)

// OUTPUTS:
// error out

#include <iostream>
#include <vector>
#include <sstream>
#include <string>
#include <filesystem>
#include <fstream>
#include <algorithm>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Core>
using namespace std;
using namespace Eigen;

vector<string> getFiles(std::filesystem::path path);
int main()
{
    // GLOBAL PLACEHOLDERS
    string END_STAGE = "1";
    string EMERGENCY_STOP = "1";
    string TASK = "tracking";
    string HOME = "30";
    string TARGET = "100";
    // Inputs
    std::filesystem::path resultingFolderPath = "/home/debian/Brain-eNet_v4/Block_2025-08-31"; // PLACEHOLDER
    // TODO: GET DATA FROM EEG CHANNEL
    vector<double> filteredEEG;
    int maxPosition = (int)67.2; // PLACEHOLDER TODO: FIX THIS
    bool stopLoop = false;
    vector<double> savedEEGVector;
    MatrixXd savedTrialData;
    // TESTING PURPOSES (using data provided by Lianne) -----------------------------
    savedTrialData.resize(8, 120);
    //  Row 0 - Scientific notation data
    savedTrialData.row(0) << -5.75761E-7, 1.17495E-6, 2.17399E-6, 1.50834E-6, 7.90988E-7, 5.37922E-7, 8.53135E-7, -1.55733E-7, -1.6466E-6, -1.96329E-6, -2.38056E-6, -3.61808E-6, -2.58602E-6, -1.77104E-6, -1.83068E-6, -7.73988E-7, 4.21888E-7, 7.62596E-7, 2.43115E-6, 3.32599E-6, 4.21414E-6, 5.40766E-6, 5.608E-6, 3.83796E-6, 2.62583E-6, 3.60236E-6, 1.44968E-6, -7.67417E-7, -3.19375E-6, -5.25059E-6, -3.03609E-6, 6.0223E-7, 2.84769E-6, 3.35003E-6, 4.16644E-6, 4.43969E-6, 2.26682E-6, 8.49766E-7, -8.39892E-7, -2.8855E-6, -5.4974E-6, -7.27137E-6, -4.59308E-6, -1.09372E-6, 2.30779E-6, 5.61306E-6, 5.96304E-6, 6.89831E-6, 6.82214E-6, 6.42964E-6, 7.00215E-6, 7.83215E-6, 7.86828E-6, 7.02815E-6, 7.24888E-6, 7.90331E-6, 7.47996E-6, 5.80255E-6, 3.00679E-6, -3.26728E-7, -3.12529E-6, -5.57693E-6, -7.69037E-6, -9.99695E-6, -8.93622E-6, -5.97003E-6, -4.28379E-6, -1.97799E-6, 1.30057E-7, 1.29542E-6, 1.12658E-7, -2.75631E-6, -5.22981E-6, -6.75181E-6, -5.3511E-6, -3.5183E-6, -2.19165E-7, 2.17933E-6, 3.82E-6, 3.51227E-6, 2.61577E-6, 9.39349E-7, -6.05898E-7, -3.64077E-6, -6.50642E-6, -6.8121E-6, -6.19838E-6, -6.49635E-6, -5.92282E-6, -4.02557E-6, -3.05367E-6, -2.68504E-6, -1.87025E-6, -2.10852E-6, -1.41146E-6, 1.73514E-7, 2.78801E-6, 6.11132E-6, 7.46213E-6, 5.75494E-6, 4.41467E-6, 4.6798E-6, 6.23079E-6, 7.696E-6, 8.5124E-6, 7.00444E-6, 4.20123E-6, 2.98656E-6, 2.664E-6, 2.04386E-6, 4.8655E-7, -3.01755E-6, -4.48613E-6, -3.78189E-6, -1.50534E-6, 1.52947E-6, 1.35341E-6, 1.4802E-7, -7.77388E-8, 3.53314E-7;

    // Row 1 - Scientific notation data
    savedTrialData.row(1) << 9.0188E-7, 3.55542E-6, 5.13118E-6, 4.20087E-6, 6.62531E-7, -1.46774E-6, -1.21224E-7, -1.66272E-6, -4.31969E-6, -4.00722E-6, -3.30692E-6, -4.16999E-6, -3.96569E-6, -4.52235E-6, -5.52307E-6, -5.16338E-6, -4.1908E-6, -3.44682E-6, -9.15655E-7, 8.30549E-7, 3.64031E-6, 7.57299E-6, 9.5635E-6, 8.35689E-6, 7.30459E-6, 8.45739E-6, 2.97025E-6, -2.23476E-6, -6.23235E-6, -8.24954E-6, -3.99582E-6, 2.311E-6, 5.54082E-6, 8.03697E-6, 1.13594E-5, 1.36813E-5, 8.91875E-6, 4.43115E-6, 1.12685E-6, -2.05151E-6, -7.87959E-6, -1.37197E-5, -1.08482E-5, -6.31595E-6, -1.58822E-6, 3.95859E-6, 5.70358E-6, 6.53569E-6, 4.95933E-6, 3.11766E-6, 4.70465E-6, 6.63146E-6, 8.1376E-6, 8.13936E-6, 9.11024E-6, 1.20803E-5, 1.41811E-5, 1.34642E-5, 1.09214E-5, 5.62109E-6, -1.82732E-6, -8.26433E-6, -1.33756E-5, -1.85601E-5, -1.62312E-5, -8.53594E-6, -5.08527E-6, -1.91961E-6, 1.77421E-6, 2.52894E-6, 7.32348E-7, -3.37651E-6, -7.37306E-6, -1.15782E-5, -1.04222E-5, -7.62563E-6, -3.39111E-6, -7.16089E-7, 1.10124E-6, 1.88321E-6, 2.69263E-6, 2.15172E-6, 1.4342E-6, -3.88906E-6, -9.39121E-6, -1.00547E-5, -9.04384E-6, -9.39394E-6, -7.98628E-6, -3.45726E-6, -1.26243E-6, 4.04836E-7, 2.54666E-6, 2.32816E-6, 2.779E-6, 4.39189E-6, 7.54574E-6, 1.2533E-5, 1.4412E-5, 1.11628E-5, 7.60432E-6, 8.51749E-6, 1.17923E-5, 1.38253E-5, 1.44793E-5, 1.07916E-5, 5.11173E-6, 1.96175E-6, 2.75513E-6, 2.52513E-6, 1.29815E-6, -2.18468E-6, -2.73254E-6, -5.57101E-7, 2.85797E-6, 7.77176E-6, 6.48806E-6, 2.71455E-6, 9.9817E-7, 9.19728E-7;

    // Row 2 - Scientific notation data
    savedTrialData.row(2) << -2.97626E-7, 4.18765E-7, 8.21827E-7, 5.55727E-7, 3.41296E-7, 2.43759E-7, 2.36035E-7, -3.373E-7, -1.04395E-6, -1.29572E-6, -1.62071E-6, -2.28261E-6, -1.9128E-6, -1.56287E-6, -1.57981E-6, -1.10832E-6, -6.18954E-7, -5.56619E-7, 8.56642E-8, 4.41416E-7, 7.66714E-7, 1.19859E-6, 1.2941E-6, 6.45483E-7, 2.53067E-7, 7.88166E-7, 9.70631E-8, -6.80475E-7, -1.60047E-6, -2.43086E-6, -1.50681E-6, 1.83774E-8, 9.85866E-7, 1.13383E-6, 1.41301E-6, 1.52339E-6, 7.72065E-7, 4.01995E-7, -3.40208E-8, -6.48527E-7, -1.46012E-6, -1.96448E-6, -7.69168E-7, 6.99395E-7, 2.10951E-6, 3.50217E-6, 3.63072E-6, 3.9519E-6, 3.82912E-6, 3.53007E-6, 3.55898E-6, 3.76648E-6, 3.70407E-6, 3.32535E-6, 3.40456E-6, 3.55374E-6, 3.0778E-6, 2.05549E-6, 6.6412E-7, -8.06211E-7, -1.85314E-6, -2.70832E-6, -3.43763E-6, -4.2154E-6, -3.5828E-6, -2.09768E-6, -8.71035E-7, 6.69726E-7, 1.9037E-6, 2.53563E-6, 1.94832E-6, 4.91736E-7, -8.43871E-7, -1.69343E-6, -1.32447E-6, -7.49724E-7, 4.6967E-7, 1.32783E-6, 1.93164E-6, 1.68886E-6, 1.14012E-6, 2.7057E-7, -4.86252E-7, -1.73063E-6, -2.85656E-6, -2.99391E-6, -2.76853E-6, -2.91237E-6, -2.70885E-6, -1.95654E-6, -1.53693E-6, -1.36585E-6, -9.94375E-7, -1.05395E-6, -7.44721E-7, -1.1438E-7, 9.57275E-7, 2.32108E-6, 2.88421E-6, 2.21777E-6, 1.73933E-6, 1.84442E-6, 2.44136E-6, 3.07079E-6, 3.47418E-6, 2.89275E-6, 1.76841E-6, 1.35462E-6, 1.24059E-6, 9.66083E-7, 2.618E-7, -1.29069E-6, -2.02522E-6, -1.85191E-6, -9.54424E-7, 2.71415E-7, 2.13257E-7, -2.12189E-7, -2.4537E-7, -3.94036E-8;

    // Row 3 - Scientific notation data
    savedTrialData.row(3) << 3.25564E-8, 8.09944E-7, 1.22076E-6, 8.95782E-7, 4.44203E-7, 2.14857E-7, 3.22922E-7, -2.62805E-7, -1.04649E-6, -1.23111E-6, -1.45017E-6, -2.08529E-6, -1.82004E-6, -1.64564E-6, -1.79242E-6, -1.41667E-6, -9.73215E-7, -9.01267E-7, -2.11308E-7, 2.13601E-7, 6.81612E-7, 1.31874E-6, 1.5399E-6, 9.13331E-7, 5.16808E-7, 1.05003E-6, 1.22135E-7, -8.39165E-7, -1.84191E-6, -2.63534E-6, -1.54033E-6, 1.7558E-7, 1.20142E-6, 1.51157E-6, 2.00372E-6, 2.27745E-6, 1.33896E-6, 7.3723E-7, 1.75528E-7, -5.3124E-7, -1.58712E-6, -2.4232E-6, -1.26896E-6, 2.21441E-7, 1.70197E-6, 3.25795E-6, 3.52296E-6, 3.88264E-6, 3.68685E-6, 3.2991E-6, 3.41737E-6, 3.70253E-6, 3.70546E-6, 3.31741E-6, 3.38607E-6, 3.69394E-6, 3.4871E-6, 2.64076E-6, 1.31889E-6, -2.83032E-7, -1.66052E-6, -2.79604E-6, -3.77512E-6, -4.84385E-6, -4.24917E-6, -2.5724E-6, -1.33106E-6, 2.14236E-7, 1.53651E-6, 2.10426E-6, 1.43943E-6, -1.1882E-7, -1.5363E-6, -2.55829E-6, -2.17236E-6, -1.47578E-6, -1.33958E-7, 8.09149E-7, 1.4939E-6, 1.41942E-6, 1.09734E-6, 3.92233E-7, -2.65109E-7, -1.66691E-6, -2.97525E-6, -3.11923E-6, -2.81453E-6, -2.88343E-6, -2.55431E-6, -1.5732E-6, -1.0763E-6, -8.64142E-7, -4.58488E-7, -5.41084E-7, -2.59223E-7, 3.83958E-7, 1.53205E-6, 3.05608E-6, 3.68364E-6, 2.89798E-6, 2.21017E-6, 2.33962E-6, 3.04834E-6, 3.7001E-6, 4.08242E-6, 3.35294E-6, 2.03001E-6, 1.49842E-6, 1.48642E-6, 1.22821E-6, 5.27242E-7, -1.03958E-6, -1.6983E-6, -1.39159E-6, -4.11235E-7, 9.44034E-7, 7.80573E-7, 1.08287E-7, -1.0164E-7, 2.34637E-8;

    // Row 4 - Scientific notation data
    savedTrialData.row(4) << -3.83985E-7, 2.57266E-7, 6.14141E-7, 3.87507E-7, 1.87839E-7, 1.5571E-7, 2.70418E-7, -1.72126E-7, -7.3637E-7, -8.40223E-7, -1.00699E-6, -1.55807E-6, -1.31963E-6, -1.16742E-6, -1.3218E-6, -9.93718E-7, -6.22536E-7, -5.96006E-7, -4.40138E-8, 2.86105E-7, 6.08432E-7, 1.05387E-6, 1.17596E-6, 5.76146E-7, 1.66545E-7, 5.60591E-7, -1.61252E-7, -8.80059E-7, -1.65779E-6, -2.30924E-6, -1.38696E-6, 5.11269E-8, 9.58099E-7, 1.16498E-6, 1.49569E-6, 1.65534E-6, 9.61584E-7, 5.7919E-7, 1.51789E-7, -4.24526E-7, -1.21293E-6, -1.78434E-6, -8.16635E-7, 4.02348E-7, 1.60461E-6, 2.85752E-6, 3.01716E-6, 3.31504E-6, 3.20301E-6, 2.95371E-6, 3.04082E-6, 3.27033E-6, 3.21741E-6, 2.82432E-6, 2.84191E-6, 2.98593E-6, 2.69033E-6, 2.0093E-6, 1.10245E-6, 1.35054E-7, -5.65045E-7, -1.21396E-6, -1.87921E-6, -2.66733E-6, -2.12607E-6, -7.47063E-7, 3.27864E-7, 1.62847E-6, 2.64261E-6, 3.00693E-6, 2.21705E-6, 5.87642E-7, -9.31756E-7, -2.04279E-6, -1.9758E-6, -1.59463E-6, -5.57813E-7, 2.12192E-7, 7.79595E-7, 6.78089E-7, 3.5008E-7, -3.0867E-7, -9.57948E-7, -2.13344E-6, -3.17971E-6, -3.28853E-6, -3.03169E-6, -3.06368E-6, -2.75061E-6, -1.9349E-6, -1.51213E-6, -1.3674E-6, -1.07151E-6, -1.16254E-6, -9.23296E-7, -3.86075E-7, 5.83726E-7, 1.86459E-6, 2.42289E-6, 1.81351E-6, 1.29773E-6, 1.3567E-6, 1.89466E-6, 2.48177E-6, 2.90623E-6, 2.4287E-6, 1.44227E-6, 1.12336E-6, 1.10763E-6, 8.75959E-7, 2.35663E-7, -1.16599E-6, -1.815E-6, -1.63299E-6, -8.39699E-7, 2.62424E-7, 1.86844E-7, -2.63675E-7, -3.69198E-7, -2.16038E-7;

    // Row 5 - Integer data
    savedTrialData.row(5) << 6, 7, 7, 7, 8, 9, 11, 12, 12, 19, 22, 23, 27, 29, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 31, 55, 57, 57, 59, 59, 59, 60, 60, 60, 59, 59, 59, 59, 58, 58, 57, 57, 56, 56, 55, 55, 54, 54, 53, 53, 53, 53, 52, 52, 52, 52, 52, 52, 52, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 52, 52, 53, 54, 55, 57, 58, 58, 58, 62, 64, 64, 64, 65, 68, 69, 70, 71, 71, 75, 75, 75, 78, 79, 79, 79;

    // Row 6 - Binary data (mostly zeros with some ones)
    savedTrialData.row(6) << 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1;

    // Row 7 - Binary data (mostly zeros with some ones)
    savedTrialData.row(7) << 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0;

    MatrixXd temp = savedTrialData.transpose();
    savedTrialData = temp;

    filteredEEG = { 9999, 9999, 9999, 9999, 9999, 9999, 9999, 9999};
    //------------------------------------------
    {
        stopLoop = (stoi(END_STAGE) == 1 || stoi(EMERGENCY_STOP) == 1);
        if (!filteredEEG.empty()) // not empty
        {
            savedEEGVector = filteredEEG;
            VectorXd col0 = savedTrialData.col(0);
            VectorXd revCol0 = col0.reverse();
            if (revCol0[0] != savedEEGVector[0])
            {
                // safely add new row to the matrix
                if (savedTrialData.size() == 0)
                    savedTrialData = Eigen::Map<RowVectorXd>(savedEEGVector.data(), savedEEGVector.size());
                else
                {
                    int curRows = savedTrialData.rows();
                    savedTrialData.conservativeResize(curRows + 1, savedTrialData.cols()); // conservative resize to not destroy existing data
                    savedTrialData.row(curRows) = Eigen::Map<RowVectorXd>(savedEEGVector.data(), savedEEGVector.size());
                }
            }

            int curRows = savedTrialData.rows();
            if (curRows > 0 && (savedTrialData(curRows - 1, 0) == 9999) && (curRows > 60))
            {
                MatrixXd transMatrix = savedTrialData.transpose();
                // Remove the entire column at index (curRows-1)
                int colToRemove = curRows - 1;
                if ((colToRemove) >= 0 && (colToRemove) < transMatrix.cols())
                {
                    // New matrix with a column less
                    MatrixXd newMatrix(transMatrix.rows(), transMatrix.cols() - 1);
                    // Copy all cols before the one to delete
                    if (colToRemove > 0)
                        newMatrix.leftCols(colToRemove) = transMatrix.leftCols(colToRemove);
                    // Copy all cols after the one to delete
                    if (colToRemove < transMatrix.cols() - 1)
                        newMatrix.rightCols(transMatrix.cols() - colToRemove - 1) = transMatrix.rightCols(transMatrix.cols() - colToRemove - 1);
                    transMatrix = newMatrix;
                }
                // Remove first 2 columns of transMatrix safely
                if (transMatrix.cols() > 2)
                {
                    MatrixXd temp = transMatrix.rightCols(transMatrix.cols() - 2);
                    savedTrialData = temp;
                }
                else
                {
                    // All columns deleted, create an empty matrix with 0 columns  (should never run IDEALLY)
                    savedTrialData = MatrixXd(transMatrix.rows(), 0);
                }

                // Get files from the provided path
                vector<string> savedFiles = getFiles(resultingFolderPath);
                string trialNumber = to_string(savedFiles.size());
                string home = (TASK == "centerout") ? "50" : HOME;
                // FILE NAME FORMAT IS THE FOLLOWING:
                string fileName = "Trial_" + trialNumber;

                // TESTING(PRINTING CONTENTS OF SAVEDTRIALDATA)-----------------------
                cout << "SAVED TRIAL DATA:" << " (" << savedTrialData.rows() << " x " << savedTrialData.cols() << "):" << endl;
                for (int i = 0; i < savedTrialData.rows(); ++i)
                {
                    cout << "  Row " << i << ": ";
                    for (int j = 0; j < savedTrialData.cols(); ++j)
                    {
                        cout << savedTrialData(i, j) << " ";
                    }
                    cout << endl;
                }
                //-----------------------------------------------------------------------------
                // TESTING(PRINTING CONTENTS OF SAVED EEG VECTOR)--------------------
                cout << "SAVED EEG VECTOR:" << endl;
                for (int i = 0; i < savedEEGVector.size(); ++i)
                {
                    cout << savedEEGVector[i] << " ";
                }
                cout << endl;
                //---------------------------------------------------------------------------------

                // TODO: FINISH OPENING/CREATING FILE, THEN STORING DATA FROM savedTrialData
                // Saving data in a csv file rather than a tdms file (method being done in labVIEW)
                // Each row in savedTrialData corresponds to a channel (this is how they are referred to in labVIEW)
                // 'Channels' are:
                // EEG1, EEG2, EEG3, EEG4, EEG5, Position, move_pr, Imagine, Move
                string channels[] = { "EEG1", "EEG2", "EEG3", "EEG4", "EEG5", "Position", "Imagine", "Move" };
                ofstream file(resultingFolderPath / (fileName + ".csv"));
                if (!file.is_open())
                {
                    cerr << "Failed to open/create file: " << fileName << endl;
                    return 1;
                }

                // Write header row with channel names
                for (int i = 0; i < savedTrialData.rows(); i++)
                {
                    file << channels[i];
                    if (i < savedTrialData.rows() - 1)
                        file << ","; // separate headers with comma
                }
                file << "\n";

                // Write data rows (transpose the data)
                for (int j = 0; j < savedTrialData.cols(); j++)
                {
                    for (int i = 0; i < savedTrialData.rows(); i++)
                    {
                        file << savedTrialData(i, j);
                        if (i < savedTrialData.rows() - 1)
                            file << ","; // separate elements with comma
                    }
                    file << "\n";
                }

                file.close();
                cout << "CSV file named " << fileName << " has been created" << endl;
                savedTrialData.resize(0, 0); // clear matrix to be empty
            } // if (curRows > 0 && (savedTrialData(curRows - 1, 0) == 9999) && (curRows > 60))
              // TESTING(PRINTING CONTENTS OF SAVEDTRIALDATA)-----------------------
            cout << "SAVED TRIAL DATA:" << " (" << savedTrialData.rows() << " x " << savedTrialData.cols() << "):" << endl;
            for (int i = 0; i < savedTrialData.rows(); ++i)
            {
                cout << "  Row " << i << ": ";
                for (int j = 0; j < savedTrialData.cols(); ++j)
                {
                    cout << savedTrialData(i, j) << " ";
                }
                cout << endl;
            }
            //-----------------------------------------------------------------------------
            // TESTING(PRINTING CONTENTS OF SAVED EEG VECTOR)--------------------
            cout << "SAVED EEG VECTOR:" << endl;
            for (int i = 0; i < savedEEGVector.size(); ++i)
            {
                cout << savedEEGVector[i] << " ";
            }
            cout << endl;
            //---------------------------------------------------------------------------------

        } // if (!filteredEEG.empty())
    }
    while (!stopLoop)
        ;
    return 0;
}
// Retrieves files from a given path
vector<string> getFiles(std::filesystem::path path)
{
    vector<string> temp;
    for (const auto& entry : std::filesystem::directory_iterator(path))
    {
        if (std::filesystem::is_regular_file(entry))
        {
            temp.push_back(entry.path().filename().string());
        }
    }
    return temp;
}

// Write saved trial data to csv file