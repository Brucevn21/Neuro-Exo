"""
EEG → Feature → SVM training pipeline
All parameters must be provided explicitly by the user.
"""

import os
import csv
import datetime
import joblib
import numpy as np
import math
import argparse

from sklearn.svm import SVC
from sklearn.preprocessing import StandardScaler
from sklearn.model_selection import StratifiedKFold
from sklearn.model_selection import train_test_split

from sklearn.pipeline import make_pipeline
from sklearn.metrics import accuracy_score, precision_score, recall_score, f1_score, confusion_matrix
from scipy.spatial.distance import mahalanobis

#added import to gerenate files to use svm.h library in c++
from libsvm.svmutil import svm_save_model
from libsvm.svm import svm_model


y_train_data = []
go_data = []


max_passes_g = 0
removal_m_g = ""
optimizer_metric_g = ""
repeat_training_g = ""
channels_g = []
go_epochs_final = None
# repeat_g
# ---------------------------------------------------------------------------
# 1) EEG loading + epoching
# ---------------------------------------------------------------------------
class EEGPreprocessor:
    def __init__(self, fs, pre, post, trigger_channel):
        self.fs = fs
        self.pre = pre
        self.post = post
        self.trigger_channel = trigger_channel

    def load_file(self, path, n_channels):
        data = np.genfromtxt(path, delimiter=",", skip_header=1)
        data = np.nan_to_num(data)
        if data.ndim == 1:
            data = data.reshape(-1, n_channels)
        if data.shape[1] != n_channels:
            raise ValueError(
                f"File {path} has {data.shape[1]} columns (expected {n_channels})."
            )
        return data

    def extract_epochs(self, signal, channel_indices):
        #print(f"[DEBUG] extract_epochs called with channel_indices: {channel_indices}")
        # --- determine which columns are X ---
        if isinstance(channel_indices, (list, np.ndarray)):
            #print(f"[DEBUG] Using list of channels: {channel_indices}")
            X = signal[:, channel_indices]  # ✅ user-specified channels
        else:
            #print(f"[DEBUG] Using first {channel_indices} channels")
            X = signal[:, :channel_indices]  # first N columns

        # --- trigger / label channel ---
        Y = signal[:, self.trigger_channel]
        #print(f"[DEBUG] Trigger channel {self.trigger_channel}, unique values: {np.unique(Y)}")
        go_idxs = np.where(np.diff(Y) > 0.5)[0]
        #print(f"[DEBUG] Found {len(go_idxs)} trigger points at indices: {go_idxs}")
        pre_samp = int(self.pre * self.fs)
        post_samp = int(self.post * self.fs)
        go_epochs, rest_epochs = [], []

        # GO epochs
        for idx in go_idxs:
            start = max(0, idx - pre_samp)
            end = min(len(X), idx + post_samp)
            go_epochs.append(X[start:end, :])

        # REST epochs (before first movement)
        if len(go_idxs) > 0 and go_idxs[0] > pre_samp:
            rest_start = 0
            rest_end = go_idxs[0] - pre_samp
            rest_epochs.append(X[rest_start:rest_end, :])

        return go_epochs, rest_epochs

    def from_folder(self, folder, total_columns, n_channels):
        go_all, rest_all = [], []
        #print(f"[DEBUG] Starting search in folder: {folder}")
        #print(f"[DEBUG] Expected columns: {total_columns}, Channel indices: {n_channels}")
        for root, _, files in os.walk(folder):
            #print(f"[DEBUG] Checking directory: {root}")
            #print(f"[DEBUG] Files found: {files}")
            for fname in sorted(files):
                if not fname.lower().endswith(".csv"):
                    print(f"[DEBUG] Skipping non-CSV file: {fname}")
                    continue
                
                # NEW LINE ADDED IN ORDER TO IGNORE THE BASELINE FILE NOW SAVED IN THE DIRECTORY -> 2/19/2026
                if "baseline" in fname.lower():
                    print(f"[DEBUG] Skipping baseline file: {fname}")
                    continue
                fpath = os.path.join(root, fname)
                signal = self.load_file(fpath, total_columns)
                #print(f"[DEBUG] Successfully loaded, shape: {signal.shape}")
                go, rest = self.extract_epochs(signal, n_channels)
                #print(f"[DEBUG] Extracted GO={len(go)}, REST={len(rest)} epochs")
                go_all.extend(go)
                rest_all.extend(rest)
        return go_all, rest_all


# ---------------------------------------------------------------------------
# 2) Feature extraction
# ---------------------------------------------------------------------------
class FeatureExtractor:
    def __init__(self, n_windows, fs):
        self.n_windows = n_windows
        self.fs = fs

    def _scalar_features(self, x, mu, sigma):

        if x.size < 2:
            return np.zeros(4)

        # 1. Most negative peak
        neg_peak = np.min(x)

        # 2. Slope via linear regression
        t = np.arange(x.size) / self.fs
        t_center = t - np.mean(t)
        denom = np.sum(t_center ** 2) + 1e-12
        slope = np.sum((x - np.mean(x)) * t_center) / denom

        # 3. Area under the curve
        area = np.trapz(x, t)

        # 4. Mahalanobis distance to baseline
        Sigma = np.array(sigma, float)
        if Sigma.ndim == 0:
            Sigma = np.array([[Sigma]])
        elif Sigma.ndim == 1:
            Sigma = np.diag(Sigma)
        Sigma += np.eye(Sigma.shape[0]) * 1e-6
        invS = np.linalg.inv(Sigma)
        mahal = mahalanobis(x[: len(mu)], mu, invS) if len(x) >= len(mu) else 0.0

        return np.array([neg_peak, slope, area, mahal], dtype=float)

    def epoch_features(self, epoch, mu, sigma):
        flat = epoch.reshape(-1)
        segs = [s for s in np.array_split(flat, self.n_windows) if s.size > 0]
        feats = np.stack([self._scalar_features(s, mu, sigma) for s in segs])
        return feats.mean(axis=0)

    def batch_features(self, epochs, mu, sigma):
        if epochs is None or len(epochs) == 0:
            raise ValueError("No epochs provided for feature extraction.")
        return np.vstack([self.epoch_features(e, mu, sigma) for e in epochs])

    def remove_outliers(self, X, proportion):
        """
        Remove a given proportion of outliers based on Euclidean distance from the mean.
        No need for mu or sigma.
        """
        if X.size == 0:
            raise ValueError("Empty feature matrix for outlier removal.")
        if not (0 <= proportion < 1):
            raise ValueError("proportion must be between 0 and 1.")

        # Compute mean and distance of each sample
        mean_vec = np.mean(X, axis=0)
        distances = np.linalg.norm(X - mean_vec, axis=1)

        # Decide how many to remove
        n_remove = int(np.floor(proportion * len(X)))
        if n_remove <= 0:
            return X

        # Keep the samples with smallest distances
        keep_idx = np.argsort(distances)[: len(X) - n_remove]
        return X[keep_idx]


# ---------------------------------------------------------------------------
# 3) SVM trainer
# ---------------------------------------------------------------------------
class SVMTrainer:
    def __init__(self, kernel, max_passes, tol):
        if kernel.lower() not in ["linear", "rbf", "poly", "sigmoid"]:
            raise ValueError("Invalid kernel; choose from 'linear', 'rbf', 'poly', 'sigmoid'.")
        self.kernel = kernel.lower()
        self.max_passes = max_passes
        self.tol = tol
        self.model = None

    def _build(self, C, gamma):
        svc = SVC(
            kernel=self.kernel,
            C=C,
            gamma=(gamma if self.kernel == "rbf" else "scale"),
            tol=self.tol,
            max_iter=self.max_passes,
        )
        return make_pipeline(StandardScaler(), svc)

    def grid_search(self, X, y, C_values, gamma_values, metric, n_folds):
        global y_train_data
        metric_map = {
            "accuracy": accuracy_score,
            "precision": lambda yt, yp: precision_score(yt, yp) if len(set(yp)) > 1 else 0.0,  #changed this, removed zero_division
            "recall": lambda yt, yp: recall_score(yt, yp) if len(set(yp)) > 1 else 0.0,
            "f1": lambda yt, yp: f1_score(yt, yp) if len(set(yp)) > 1 else 0.0,
        }
        scorer = metric_map[metric.lower()]
        cv = StratifiedKFold(n_splits=n_folds, shuffle=True, random_state=42)

        best_score, best_params = -np.inf, None
        for C in C_values:
            gammas = gamma_values if self.kernel == "rbf" else [None]
            for g in gammas:
                fold_scores = []
                for tr, te in cv.split(X, y):
                    y_train_data = y[tr] # This for saving data later on.
                    model = self._build(C, g)
                    model.fit(X[tr], y[tr])
                    y_pred = model.predict(X[te])
                    fold_scores.append(scorer(y[te], y_pred))
                avg = np.mean(fold_scores)
                print(f"C={C}, gamma={g}, {metric.upper()}={avg:.3f}")
                if avg > best_score:
                    best_score, best_params = avg, {"C": C, "gamma": g}

        self.model = self._build(best_params["C"], best_params["gamma"])
        self.model.fit(X, y)
        print(f"[✔] Best {metric.upper()}: {best_score:.3f}")
        return best_params, best_score


# ---------------------------------------------------------------------------
# 4) Evaluation + saving
# ---------------------------------------------------------------------------
def evaluate_model(model, X, y):
    y_pred = model.predict(X)

    # Compute confusion matrix
    tn, fp, fn, tp = confusion_matrix(y, y_pred).ravel()

    return {
        "Accuracy": accuracy_score(y, y_pred),
        "Precision": precision_score(y, y_pred) if len(set(y_pred)) > 1 else 0.0,  # Removed zero_division
        "Recall": recall_score(y, y_pred) if len(set(y_pred)) > 1 else 0.0,
        "F1": f1_score(y, y_pred) if len(set(y_pred)) > 1 else 0.0,
        "True Negatives": int(tn),
        "False Positives": int(fp),
        "False Negatives": int(fn),
        "True Positives": int(tp),
    }


def save_model(model, metrics, params,y_train, epochs_number, save_dir):
    os.makedirs(save_dir, exist_ok=True)
    # model_path = os.path.join(save_dir, "trained_svm.pkl")
    # joblib.dump(model, model_path)
    save_model_to_csv(model, metrics,params,y_train,epochs_number, save_dir)

    # --- Evaluate + Save ---
    # metrics = evaluate_model(trainer.model, X_val, y_val)
    # save_model(trainer.model, metrics, best_params, save_dir)


    log_path = os.path.join(save_dir, "log/svm_log.csv")  #move into a different directory
    entry = {"date": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), **metrics, **params}
    with open(log_path, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=entry.keys())
        if f.tell() == 0:
            writer.writeheader()
        writer.writerow(entry)
    # print(f"[✔] Model saved at {model_path}")
    return log_path



def save_model_to_csv(model, metrics,training_settings, y_train,epochs_number,base_dir="/home/debian/Desktop/subject_model"):
    """
    Save model parameters and performance metrics into a structured CSV.
    """
    y_train = np.array(y_train) # ✅ ensure y_train is a NumPy array
    print(y_train)
    # === Prepare directories ===
    #csv_dir = os.path.join(base_dir, "SVM_MODELS_CSV")  // do not add anymore
    csv_dir = base_dir;
    os.makedirs(csv_dir, exist_ok=True)

    local_name = "Optimal_Model_0"
    outlier_prop = 0.15
    fractional_part, integer_part = math.modf(outlier_prop)
    fractional_string = str(int(fractional_part*100))
    global removal_m_g
    if removal_m_g == "None":
        removal_m_g = 0
    elif removal_m_g == "Go only":
        removal_m_g = 1
    else:
        removal_m_g = 2

    global optimizer_metric_g
    if optimizer_metric_g == "f1":
        optimizer_metric_g = 0
    elif optimizer_metric_g == "accuracy":
        optimizer_metric_g = 1
    else:
        optimizer_metric_g = 2

    global repeat_training_g
    if repeat_training_g =="No":
        repeat_training_g = 0
    else:
        repeat_training_g = 1

    global channels_g
    binary = [1 if ch in channels_g else 0 for ch in range(1, 6)]
    binary_str = "".join(str(x) for x in binary)
    # accuracy = data['metrics']['Accuracy']
    acc = metrics['Accuracy']
    acc_frac, acc_int = math.modf(acc)
    local_name = local_name+fractional_string+"_"+ str(max_passes_g) +"_"+str(removal_m_g)+"_"+str(optimizer_metric_g)+"_"+str(repeat_training_g)+"_"+binary_str+"_"+str(int(acc_frac*100))+".csv"
    print(local_name)

    # optimizer_metric_g = metric
    # repeat_training_g = repeat_g
    # channels = n_channels

    csv_path = os.path.join(csv_dir, local_name)

    # ✅ handle both Pipeline and plain SVC
    if hasattr(model, "named_steps") and "svc" in model.named_steps:
        svc = model.named_steps["svc"]
    else:
        svc = model    # ✅ handle both Pipeline and plain SVC
    if hasattr(model, "named_steps") and "svc" in model.named_steps:
        svc = model.named_steps["svc"]
    else:
        svc = model
    # === Extract parameters ===
    # svc = model.named_steps['svc']  # assuming pipeline: StandardScaler + SVC
    kernel = svc.kernel
    C_opt = svc.C
    gamma_opt = svc.gamma
    coef = getattr(svc, 'coef_', None)
    support_vectors = getattr(svc, 'support_vectors_', None)

    dual_coef = getattr(svc, 'dual_coef_', None)
    alpha_idx = getattr(svc, 'dual_coef_', None).ravel()  # alpha_i * y_i in sk
    intercept = getattr(svc, 'intercept_', None)
    classes = getattr(svc, 'classes_', None)
    training_idx = getattr(svc, 'support_', None) # indices of support vectors
    label_idx = y_train[svc.support_] if hasattr(svc, 'support_') else None

    # === Extract performance ===
    print("PERFORMANCE")
    print(metrics)
    acc = metrics.get('Accuracy', None)
    prec = metrics.get('Precision', None)
    rec = metrics.get('Recall', None)
    fscore = metrics.get('F1', None)
    tn = metrics.get('True Negatives', None)
    tp = metrics.get('True Positives', None)
    fn = metrics.get('False Negatives', None)
    fp = metrics.get('False Positives', None)

    # === Write to CSV ===
    with open(csv_path, mode='w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Section", "Parameter", "Value"])

        writer.writerow(["Hyperparameters", "Kernel Type", kernel])
        writer.writerow(["Hyperparameters", "C_opt", C_opt])
        writer.writerow(["Hyperparameters", "gamma_opt", gamma_opt])

        writer.writerow(["Performance", "Accuracy", acc])
        writer.writerow(["Performance", "Precision", prec])
        writer.writerow(["Performance", "Recall", rec])
        writer.writerow(["Performance", "F-score", fscore])
        writer.writerow(["Performance", "True Negatives", tn])
        writer.writerow(["Performance", "False Negatives", fn])
        writer.writerow(["Performance", "True Positives", tp])
        writer.writerow(["Performance", "False Positives", fp])

        writer.writerow(["Weights", "w (coef_)", coef.tolist() if coef is not None else ""])
        writer.writerow(["Support Vectors", "Vectors", support_vectors.tolist() if support_vectors is not None else ""])
        writer.writerow(["Dual Coefficients", "Alpha", dual_coef.tolist() if dual_coef is not None else ""])
        writer.writerow(["Bias", "b (intercept_)", intercept.tolist() if intercept is not None else ""])
        writer.writerow(["Labels", "Classes", classes.tolist() if classes is not None else ""])

        # ✅ Added these lines
        writer.writerow(["labels", "label_idx", label_idx.tolist() if label_idx is not None else ""])
        writer.writerow(["Support Vector Indices", "training_idx", training_idx.tolist() if training_idx is not None else ""])
        writer.writerow(["Flattened Alpha", "alpha_idx", alpha_idx.tolist() if alpha_idx is not None else ""])

        writer.writerow(["Go_epochs", "After outlier removal",go_epochs_final.tolist() if go_epochs_final is not None else ""])

        writer.writerow(["Epochs", "Epochs", epochs_number])

    print(f"MODEL_FILE:{csv_path}")

# ---------------------------------------------------------------------------
# NEW ADDITION TO GENERATE MODEL FILES FOR C++
# ---------------------------------------------------------------------------
def save_libsvm_minimal(pipeline, path):
    import ctypes
    from libsvm.svm import svm_parameter, svm_node
    from libsvm import svm as libsvm_module  # <-- ADD THIS LINE AT THE TOP
    
    svc = pipeline.named_steps["svc"]

    model = svm_model()
    
    # Set parameters
    model.param.svm_type = 0          # C_SVC
    model.param.kernel_type = 2       # RBF
    model.param.gamma = svc._gamma
    model.param.C = svc.C

    # Number of classes
    model.nr_class = len(svc.classes_)
    
    # Convert classes to ctypes array
    classes = svc.classes_.astype(int)
    model.label = (ctypes.c_int * len(classes))(*classes)
    
    # Convert intercept to ctypes array
    rho_vals = (-svc.intercept_).ravel()
    model.rho = (ctypes.c_double * len(rho_vals))(*rho_vals)
    
    # Support vectors - convert to svm_node format
    n_sv = len(svc.support_vectors_)
    n_features = svc.support_vectors_.shape[1]
    
    # Create array of pointers to svm_node arrays
    sv_array = (ctypes.POINTER(svm_node) * n_sv)()
    for i, sv in enumerate(svc.support_vectors_):
        # Each support vector needs n_features + 1 nodes (last one with index=-1)
        nodes = (svm_node * (n_features + 1))()
        for j, val in enumerate(sv):
            nodes[j].index = j + 1  # 1-indexed
            nodes[j].value = val
        nodes[n_features].index = -1  # terminator
        sv_array[i] = ctypes.cast(nodes, ctypes.POINTER(svm_node))
    
    model.SV = sv_array
    
    # Dual coefficients
    dual_coef = svc.dual_coef_
    n_coef = dual_coef.shape[1]
    coef_array = (ctypes.POINTER(ctypes.c_double) * (model.nr_class - 1))()
    for i in range(model.nr_class - 1):
        coef_vals = dual_coef[i, :].copy()
        coef_array[i] = (ctypes.c_double * n_coef)(*coef_vals)
    
    model.sv_coef = coef_array
    
    # Number of support vectors per class
    model.l = n_sv  # total number of support vectors
    nSV_array = (ctypes.c_int * model.nr_class)()
    n_sv_per_class = svc.n_support_
    for i in range(model.nr_class):
        nSV_array[i] = n_sv_per_class[i]
    model.nSV = nSV_array

    # REPLACE THE OLD svm_save_model CALL WITH THIS:
    libsvm_module.libsvm.svm_save_model(path.encode(), ctypes.pointer(model))
    print(f"[✔] LibSVM model saved to {path}")


def save_scaler_minimal(pipeline, save_dir):
    scaler = pipeline.named_steps["standardscaler"]
    np.savetxt(os.path.join(save_dir, "scaler_mean.txt"), scaler.mean_)
    np.savetxt(os.path.join(save_dir, "scaler_scale.txt"), scaler.scale_)

# ---------------------------------------------------------------------------
# 5) Full training pipeline (no defaults)
# ---------------------------------------------------------------------------
def train_svm_complete(
        folder, total_columns,
        n_channels,
        metric,
        trigger_channel,
        fs,
        pre,
        post,
        n_windows,
        outlier_prop,
        kernel,
        C_values,
        gamma_values,
        n_folds,
        tol,
        max_passes,
        save_dir,
        removal_method,
        repeat
):
    print("Started")

    global max_passes_g
    max_passes_g = max_passes

    global removal_m_g
    removal_m_g = removal_method

    global optimizer_metric_g
    optimizer_metric_g = metric

    global channels_g
    channels_g = n_channels

    global repeat_training_g
    repeat_training_g = repeat
    # --- Preprocessing ---
    prep = EEGPreprocessor(fs=fs, pre=pre, post=post, trigger_channel=trigger_channel)
    go_epochs, rest_epochs = prep.from_folder(folder, total_columns, n_channels)
    if len(go_epochs) == 0 or len(rest_epochs) == 0:
        raise ValueError("No GO or REST epochs detected.")

    # --- Baseline stats ---
    # --- baseline μ, Σ from raw REST epochs (for feature computation) ---
    rest_concat = np.vstack(rest_epochs)  # samples × channels
    mu_raw = np.mean(rest_concat, axis=0)  # mean per channel
    Sigma_raw = np.cov(rest_concat, rowvar=False)  # cov per channel
    Sigma_raw += np.eye(Sigma_raw.shape[0]) * 1e-6  # regularize

    # --- Feature extraction ---
    fx = FeatureExtractor(n_windows=n_windows, fs=fs)
    X_go, X_rest = fx.batch_features(go_epochs, mu_raw, Sigma_raw), fx.batch_features(rest_epochs, mu_raw, Sigma_raw)
    print(f"[INFO] Features: GO={X_go.shape}, REST={X_rest.shape}")

    # --- Outlier removal ---
    if removal_method != "None":
        print(f"[INFO] Removing {outlier_prop * 100:.1f}% outliers.")
        if removal_method == "Go only":
            X_go = fx.remove_outliers(X_go, outlier_prop)
        else:
            X_go = fx.remove_outliers(X_go, outlier_prop)
            X_rest = fx.remove_outliers(X_rest, outlier_prop)
    else:
        print(f"[INFO] Removing None outliers.")

    global go_epochs_final;

    go_epochs_final = X_go;
    # --- Build dataset ---
    X = np.vstack([X_go, X_rest])
    y = np.concatenate([np.ones(X_go.shape[0], int), np.zeros(X_rest.shape[0], int)])
    print(f"[INFO] Dataset: X={X.shape}, y={y.shape}")

    # --- Split data before training ---
    X_train, X_val, y_train, y_val = train_test_split(
        X,
        y,
        test_size=0.2,  # <-- 20% for validating
        stratify=y,  # keeps class balance
        random_state=42
    )

    # --- SVM training ---
    trainer = SVMTrainer(kernel=kernel, max_passes=max_passes, tol=tol)
    best_params, score = trainer.grid_search(X_train, y_train, C_values, gamma_values, metric, n_folds)
    print(f"Best params: {best_params}, {metric.upper()}={score:.3f}")

    # --- Evaluate + Save ---
    metrics = evaluate_model(trainer.model, X_val, y_val)
    save_model(trainer.model, metrics, best_params, y_train, X.shape[0], save_dir)

    #New addition to generate files for c++ to use svm.h library   -> DONT THINK I WILL NEED THIS ANYMORE SO COMMENTING OUT, 2/19/2026
    #save_libsvm_minimal(trainer.model, os.path.join(save_dir, "go_nogo.model"))
    #save_scaler_minimal(trainer.model, save_dir)

    return {"metrics": metrics, "params": best_params}


# ---------------------------------------------------------------------------
# 6) Example explicit call (user provides ALL parameters)
# ---------------------------------------------------------------------------

def parse_arguments():
    parser = argparse.ArgumentParser(description='Train SVM model for EEG data')

    # Required arguments
    parser.add_argument('--folder', type=str, required=True,
                        help='Path to folder containing EEG CSV files')
    parser.add_argument('--save_dir', type=str, required=True,
                        help='Directory to save trained model')

    # Training parameters
    parser.add_argument('--max_passes', type=int, default=300,
                        help='Maximum number of iterations for SVM training')
    parser.add_argument('--removal_method', type=str, default='Go only',
                        choices=['None', 'Go only', 'Both'],
                        help='Outlier removal method')
    parser.add_argument('--channels', type=str, default='1,2,3,4,5',
                        help='Comma-separated list of channel indices (1-based)')
    parser.add_argument('--metric', type=str, default='accuracy',
                        choices=['accuracy', 'precision', 'recall', 'f1'],
                        help='Optimization metric')
    parser.add_argument('--repeat', type=str, default='No',
                        choices=['Yes', 'No'],
                        help='Repeat training with different parameters')
    parser.add_argument('--outlier_prop', type=float, default=0.10,
                        help='Proportion of outliers to remove (0.0-1.0)')

    return parser.parse_args()

if __name__ == "__main__":
    args = parse_arguments()

    # Parse channel list
    channels = [int(ch) for ch in args.channels.split(',')]

    # Default hyperparameter search space
    C_values = [0.01, 0.1, 10, 100, 1000]
    gamma_values = [1, 5, 10, 50, 100, 0.2, 0.5, 0.8, 0.1] # Removed the 0

    print(f"Training with parameters:")
    print(f"  Folder: {args.folder}")
    print(f"  Channels: {channels}")
    print(f"  Max passes: {args.max_passes}")
    print(f"  Removal method: {args.removal_method}")
    print(f"  Metric: {args.metric}")
    print(f"  Repeat: {args.repeat}")
    print(f"  Proportion to Remove: {args.outlier_prop}")

    results = train_svm_complete(
        folder=args.folder,
        total_columns=14,  #14 now with eog cols and imu data  -> old was 8
        n_channels=channels,
        metric=args.metric,
        trigger_channel=13,  #13 now with the new format   -> old was 6
        fs=20,
        pre=0.5,
        post=1.0,
        n_windows=11,
        outlier_prop=args.outlier_prop,
        kernel='rbf',
        C_values=C_values,
        gamma_values=gamma_values,
        n_folds=4,
        tol=1e-6,
        max_passes=args.max_passes,
        save_dir=args.save_dir,
        removal_method=args.removal_method,
        repeat=args.repeat
    )

    print("Training complete:", results)

    # Second training run if repeat is enabled
    if args.repeat == "Yes":
        print("\n=== Starting second training run ===")
        results = train_svm_complete(
            folder=args.folder,
            total_columns=14, #14 now with eog cols and imu data  -> old was 8
            n_channels=channels,
            metric=args.metric,
            trigger_channel=13, #13 now with the new format   -> old was 6
            fs=20,
            pre=0.5,
            post=1.0,
            n_windows=11,
            outlier_prop=args.outlier_prop,
            kernel='rbf',
            C_values=C_values,
            gamma_values=gamma_values,
            n_folds=4,
            tol=1e-6,
            max_passes=300,
            save_dir=args.save_dir,
            removal_method="None",
            repeat=args.repeat
        )
        print("Second training complete:", results)


        # Change the name of the file system to represent the same structure
        # Verify the training indx that they go out of the way

        # Optimal_Model__01_20_2_0_0_11111_83.dat



